//
//  CameraRenderer.swift
//  StrayScanner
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

/// How strongly the depth is laid over the camera image: 0 camera only, 1 depth only.
let DepthOverlayUserDefaultsKey: String = "DepthOverlayStrength"
var depthOverlayStrength: Float {
    UserDefaults.standard.object(forKey: DepthOverlayUserDefaultsKey) == nil ? 0.45
        : min(max(UserDefaults.standard.float(forKey: DepthOverlayUserDefaultsKey), 0), 1)
}

enum RenderMode {
    case depth
    case rgb
}

class CameraRenderer {
    private var device: MTLDevice!
    private let rgbLayer: CAMetalLayer
    private let depthLayer: CAMetalLayer
    private var vertexBuffer: MTLBuffer!
    private var rgbPipelineState: MTLRenderPipelineState!
    private var depthPipelineState: MTLRenderPipelineState!
    private var commandQueue: MTLCommandQueue!
    private var rgbTextureY: MTLTexture!
    private var rgbTextureCbCr: MTLTexture!
    private var depthTexture: MTLTexture!
    private lazy var textureCache: CVMetalTextureCache = makeTextureCache()
    
    public var renderMode: RenderMode = RenderMode.depth 

    /// How the screen is turned and the size of the view the picture fills; the picture is
    /// turned to match (the source's display transform: ARKit's own, or the same worked out from
    /// the picture's size for the camera alone, FrameDisplay). Before 4 Dec 2026 the screen was
    /// always portrait and the turn was fixed in `vertexData`, which is what this gives in portrait.
    private var orientation: UIInterfaceOrientation = .portrait
    private var viewport: CGSize = .zero
    private var vertices: [Float] = vertexData

    func show(orientation: UIInterfaceOrientation, viewport: CGSize) {
        self.orientation = orientation
        self.viewport = viewport
    }

    init(rgbLayer: CAMetalLayer, depthLayer: CAMetalLayer) {
        self.rgbLayer = rgbLayer
        self.depthLayer = depthLayer
        initMetal()
    }

    func render(frame: CameraFrame, source: FrameSource) {
        updateVertices(source: source)
        switch (renderMode) {
            case .depth:
                // The camera image with the depth over it as colour.
                updateRGBTexture(frame: frame)
                updateDepthTexture(frame: frame)
                renderDepth()
            case .rgb:
                updateRGBTexture(frame: frame)
                renderRGB()
        }
    }

    private func renderRGB() {
        guard let drawable = rgbLayer.nextDrawable() else { return }
        let renderPassDescriptor = MTLRenderPassDescriptor()
        renderPassDescriptor.colorAttachments[0].texture = drawable.texture
        renderPassDescriptor.colorAttachments[0].loadAction = .clear
        renderPassDescriptor.colorAttachments[0].clearColor = MTLClearColor(red: 0.1, green: 0.1, blue: 0.1, alpha: 1.0)

        let commandBuffer = commandQueue.makeCommandBuffer()!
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

        commandBuffer.present(drawable)
        commandBuffer.commit()
    }

    private func renderDepth() {
        guard let drawable = depthLayer.nextDrawable() else { return }

        let renderPassDescriptor = MTLRenderPassDescriptor()
        renderPassDescriptor.colorAttachments[0].texture = drawable.texture
        renderPassDescriptor.colorAttachments[0].loadAction = .clear
        renderPassDescriptor.colorAttachments[0].clearColor = MTLClearColor(red: 0.1, green: 0.1, blue: 0.1, alpha: 1.0)

        let commandBuffer = commandQueue.makeCommandBuffer()!
        let renderEncoder = commandBuffer.makeRenderCommandEncoder(descriptor: renderPassDescriptor)!
        renderEncoder.pushDebugGroup("Depth")
        renderEncoder.setCullMode(.none)
        renderEncoder.label = "DepthEncoder"
        renderEncoder.setRenderPipelineState(depthPipelineState)
        renderEncoder.setVertexBytes(vertices, length: vertices.count * MemoryLayout<Float>.size, index: 0)
        renderEncoder.setVertexBuffer(vertexBuffer, offset: 0, index: 1)
        guard rgbTextureY != nil, rgbTextureCbCr != nil, depthTexture != nil else {
            renderEncoder.endEncoding()
            commandBuffer.commit()
            return
        }
        renderEncoder.setFragmentTexture(rgbTextureY, index: 0)
        renderEncoder.setFragmentTexture(rgbTextureCbCr, index: 1)
        renderEncoder.setFragmentTexture(depthTexture, index: 2)
        var strength = depthOverlayStrength
        renderEncoder.setFragmentBytes(&strength, length: MemoryLayout<Float>.size, index: 0)
        renderEncoder.drawPrimitives(type: .triangleStrip, vertexStart: 0, vertexCount: 4)
        renderEncoder.popDebugGroup()
        renderEncoder.endEncoding()

        commandBuffer.present(drawable)
        commandBuffer.commit()
    }

    private func initMetal() {
        device = MTLCreateSystemDefaultDevice()
        rgbLayer.device = device
        rgbLayer.pixelFormat = .bgra8Unorm
        rgbLayer.framebufferOnly = true

        depthLayer.device = device
        depthLayer.pixelFormat = .bgra8Unorm
        depthLayer.framebufferOnly = true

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

        let depthPipeline = MTLRenderPipelineDescriptor()
        depthPipeline.label = "DepthView"
        depthPipeline.vertexFunction = vertexFunction
        depthPipeline.fragmentFunction = defaultLibrary.makeFunction(name: "depthOverlayFragment")
        depthPipeline.vertexDescriptor = imagePlaneVertexDescriptor
        depthPipeline.colorAttachments[0].pixelFormat = depthLayer.pixelFormat
        depthPipeline.rasterSampleCount = 1

        rgbPipelineState = try! device.makeRenderPipelineState(descriptor: pipeline)
        depthPipelineState = try! device.makeRenderPipelineState(descriptor: depthPipeline)

        commandQueue = device.makeCommandQueue()
    }

    /// Texture coordinates for the four corners of the view: where each corner of the screen
    /// (0,0 top left to 1,1 bottom right) lies in the camera picture. The view has the picture's
    /// shape as shown, so nothing is cut off. Passed with each draw (setVertexBytes), so a frame
    /// still on the GPU never reads coordinates that are being changed.
    private func updateVertices(source: FrameSource) {
        guard viewport.width > 0, viewport.height > 0 else { return }
        let turned = FrameDisplayOrientation(rawValue: orientation.rawValue) ?? .portrait
        let toCamera = source.displayTransform(for: turned, viewportSize: viewport).inverted()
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
        rgbTextureY = createTexture(fromPixelBuffer: colorImage, pixelFormat: .r8Unorm, planeIndex: 0)!
        rgbTextureCbCr = createTexture(fromPixelBuffer: colorImage, pixelFormat: .rg8Unorm, planeIndex: 1)!
    }

    private func updateDepthTexture(frame: CameraFrame) {
        guard let sceneDepth = frame.depth else { return }
        let depthImage = sceneDepth.depthMap
        depthTexture = createTexture(fromPixelBuffer: depthImage, pixelFormat: .r32Float, planeIndex: 0)
    }

    private func createTexture(fromPixelBuffer pixelBuffer: CVPixelBuffer, pixelFormat: MTLPixelFormat, planeIndex: Int) -> MTLTexture? {
        var mtlTexture: MTLTexture? = nil
        let width = CVPixelBufferGetWidthOfPlane(pixelBuffer, planeIndex)
        let height = CVPixelBufferGetHeightOfPlane(pixelBuffer, planeIndex)

        var texture: CVMetalTexture? = nil
        let status = CVMetalTextureCacheCreateTextureFromImage(nil, textureCache, pixelBuffer, nil, pixelFormat, width, height, planeIndex, &texture)
        if status == kCVReturnSuccess {
            mtlTexture = CVMetalTextureGetTexture(texture!)
        }

        return mtlTexture
    }

    private func makeTextureCache() -> CVMetalTextureCache {
        var cache: CVMetalTextureCache!
        CVMetalTextureCacheCreate(nil, nil, device, nil, &cache)
        return cache
    }

}
