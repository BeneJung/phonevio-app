//
//  CameraRenderer.swift
//  PhoneVIO
//
//  Created by Kenneth Blomqvist on 12/20/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//

import Foundation
import Metal
import UIKit
import CoreVideo

let vertexData: [Float] = [
    -1.0, -1.0, 1.0, 1.0,
     1.0, -1.0, 1.0, 0.0,
    -1.0,  1.0, 0.0, 1.0,
     1.0,  1.0, 0.0, 0.0
]

class CameraRenderer {
    private var device: MTLDevice!
    private let rgbLayer: CAMetalLayer
    private var vertexBuffer: MTLBuffer!
    private var rgbPipelineState: MTLRenderPipelineState!
    private var commandQueue: MTLCommandQueue!
    private var rgbTextureY: MTLTexture!
    private var rgbTextureCbCr: MTLTexture!
    // What the two textures are made from: kept until the GPU has drawn them (see `renderRGB`).
    // Let go at once, the camera could fill the picture again while it was still being drawn,
    // which showed another picture for a frame (21 Dec 2026, with the preview in step with the
    // points, whose pictures are drawn a few ms later).
    private var heldImage: CVPixelBuffer?
    private var heldTextures: [CVMetalTexture] = []
    private var lastShown: Double = -.infinity   // the newest picture drawn: an older one is never drawn after it
    private lazy var textureCache: CVMetalTextureCache = makeTextureCache()
    
    /// How the screen is turned and the size of the view the picture fills; the picture is
    /// turned to match (ARKit's display transform).
    private var orientation: UIInterfaceOrientation = .portrait
    private var viewport: CGSize = .zero
    private var vertices: [Float] = vertexData

    func show(orientation: UIInterfaceOrientation, viewport: CGSize) {
        let changed = orientation != self.orientation || viewport != self.viewport
        self.orientation = orientation
        self.viewport = viewport
        // The last picture again, at once in the new shape. Otherwise the layer stretches the
        // old one, drawn for the old shape and turn, into the new frame until the next picture
        // comes (up to 1/30 s with the preview in step with the points): an older picture,
        // turned by 90 degrees and stretched, for a frame (21 Dec 2026).
        if changed, let last = last {
            updateVertices(camera: last.camera)
            updateRGBTexture(frame: last.frame)
            renderRGB()
        }
    }
    private var last: (frame: CameraFrame, camera: ArkitCamera)?   // the newest picture drawn

    init(layer: CAMetalLayer) {
        self.rgbLayer = layer
        initMetal()
    }

    /// Every picture appears with the current Core Animation transaction, so together with the
    /// dots drawn over it at the same time (LiveGuidance.onTrackedFrame). Always this one way:
    /// mixed with pictures presented on their own, the two kinds reached the screen out of
    /// order and an older picture flashed up for a frame (21 Dec 2026).
    func render(frame: CameraFrame, camera: ArkitCamera) {
        // Back in time would show a picture already gone by for a frame.
        guard frame.timestamp > lastShown else { return }
        lastShown = frame.timestamp
        last = (frame, camera)
        updateVertices(camera: camera)
        updateRGBTexture(frame: frame)
        renderRGB()
    }

    private func renderRGB() {
        guard let drawable = rgbLayer.nextDrawable() else { return }
        let renderPassDescriptor = MTLRenderPassDescriptor()
        renderPassDescriptor.colorAttachments[0].texture = drawable.texture
        renderPassDescriptor.colorAttachments[0].loadAction = .clear
        renderPassDescriptor.colorAttachments[0].clearColor = MTLClearColor(red: 0.1, green: 0.1, blue: 0.1, alpha: 1.0)

        let commandBuffer = commandQueue.makeCommandBuffer()!
        let image = heldImage, textures = heldTextures
        commandBuffer.addCompletedHandler { _ in _ = image; _ = textures }   // held until drawn
        let renderEncoder = commandBuffer.makeRenderCommandEncoder(descriptor: renderPassDescriptor)!
        renderEncoder.pushDebugGroup("RGB")
        renderEncoder.setCullMode(.none)
        renderEncoder.label = "CustomCameraViewEncoder"
        renderEncoder.setRenderPipelineState(rgbPipelineState)
        renderEncoder.setVertexBytes(vertices, length: vertices.count * MemoryLayout<Float>.size, index: 0)
        renderEncoder.setVertexBuffer(vertexBuffer, offset: 0, index: 1)
        renderEncoder.setFragmentTexture(rgbTextureY, index: 0)
        renderEncoder.setFragmentTexture(rgbTextureCbCr, index: 1)
        renderEncoder.drawPrimitives(type: .triangleStrip, vertexStart: 0, vertexCount: 4)
        renderEncoder.popDebugGroup()
        renderEncoder.endEncoding()

        commandBuffer.commit()
        commandBuffer.waitUntilScheduled()
        drawable.present()
    }

    private func initMetal() {
        device = MTLCreateSystemDefaultDevice()
        rgbLayer.presentsWithTransaction = true
        rgbLayer.device = device
        rgbLayer.pixelFormat = .bgra8Unorm
        rgbLayer.framebufferOnly = true

        let dataSize = vertexData.count * MemoryLayout<Float>.size
        vertexBuffer = device.makeBuffer(bytes: vertexData, length: dataSize, options: [])

        let imagePlaneVertexDescriptor = MTLVertexDescriptor()
        // Vertices.
        imagePlaneVertexDescriptor.attributes[0].format = .float2
        imagePlaneVertexDescriptor.attributes[0].offset = 0
        imagePlaneVertexDescriptor.attributes[0].bufferIndex = 0

        // Texture coordinates.
        imagePlaneVertexDescriptor.attributes[1].format = .float2
        imagePlaneVertexDescriptor.attributes[1].offset = 8
        imagePlaneVertexDescriptor.attributes[1].bufferIndex = 0

        // Buffer layout.
        imagePlaneVertexDescriptor.layouts[0].stride = 16
        imagePlaneVertexDescriptor.layouts[0].stepRate = 1
        imagePlaneVertexDescriptor.layouts[0].stepFunction = .perVertex

        let defaultLibrary = device.makeDefaultLibrary()!

        let pipeline = MTLRenderPipelineDescriptor()
        pipeline.label = "CustomCameraView"
        let vertexFunction = defaultLibrary.makeFunction(name: "drawRectangle")
        pipeline.vertexFunction = vertexFunction
        pipeline.fragmentFunction = defaultLibrary.makeFunction(name: "displayTexture")
        pipeline.vertexDescriptor = imagePlaneVertexDescriptor
        pipeline.colorAttachments[0].pixelFormat = .bgra8Unorm
        pipeline.rasterSampleCount = 1

        rgbPipelineState = try! device.makeRenderPipelineState(descriptor: pipeline)

        commandQueue = device.makeCommandQueue()
    }

    /// Texture coordinates for the four corners of the view: where each corner of the screen
    /// (0,0 top left to 1,1 bottom right) lies in the camera picture. The view has the picture's
    /// shape as shown, so nothing is cut off. Passed with each draw (setVertexBytes), so a frame
    /// still on the GPU never reads coordinates that are being changed.
    private func updateVertices(camera: ArkitCamera) {
        guard viewport.width > 0, viewport.height > 0 else { return }
        let toCamera = camera.displayTransform(for: orientation, viewportSize: viewport).inverted()
        // Corners in the order of vertexData: bottom left, bottom right, top left, top right.
        let corners = [CGPoint(x: 0, y: 1), CGPoint(x: 1, y: 1), CGPoint(x: 0, y: 0), CGPoint(x: 1, y: 0)]
        for (i, corner) in corners.enumerated() {
            let p = corner.applying(toCamera)
            vertices[4 * i + 2] = Float(p.x)
            vertices[4 * i + 3] = Float(p.y)
        }
    }

    private func updateRGBTexture(frame: CameraFrame) {
        let colorImage = frame.image
        heldImage = colorImage
        heldTextures = []
        rgbTextureY = createTexture(fromPixelBuffer: colorImage, pixelFormat: .r8Unorm, planeIndex: 0)!
        rgbTextureCbCr = createTexture(fromPixelBuffer: colorImage, pixelFormat: .rg8Unorm, planeIndex: 1)!
    }

    private func createTexture(fromPixelBuffer pixelBuffer: CVPixelBuffer, pixelFormat: MTLPixelFormat, planeIndex: Int) -> MTLTexture? {
        var mtlTexture: MTLTexture? = nil
        let width = CVPixelBufferGetWidthOfPlane(pixelBuffer, planeIndex)
        let height = CVPixelBufferGetHeightOfPlane(pixelBuffer, planeIndex)

        var texture: CVMetalTexture? = nil
        let status = CVMetalTextureCacheCreateTextureFromImage(nil, textureCache, pixelBuffer, nil, pixelFormat, width, height, planeIndex, &texture)
        if status == kCVReturnSuccess {
            mtlTexture = CVMetalTextureGetTexture(texture!)
            heldTextures.append(texture!)
        }

        return mtlTexture
    }

    private func makeTextureCache() -> CVMetalTextureCache {
        var cache: CVMetalTextureCache!
        CVMetalTextureCacheCreate(nil, nil, device, nil, &cache)
        return cache
    }

}
