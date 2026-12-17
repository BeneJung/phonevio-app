# PhoneVIO app icon (final, 4 Dec 2026)

An italic "P" drawn as a camera trajectory on a dot grid. It starts in the ring at the bottom, passes
two keyframes (blue pyramids), and ends in the current camera (amber), which looks back at the stem
without touching it: the loop is not closed. The cameras are real 3D pyramids (front face, one side
face, image plane), slightly rotated and projected.

`preview-light.png` and `preview-dark.png` show both appearances.

## Colours

| Element | Light | Dark |
|---|---|---|
| Background (Icon Composer fill) | `#EAF0F7` | `#0B1E3F` |
| Dot grid (`0-dots.svg`) | `#B9C2CF` | `#315880` |
| Trajectory (`1-trajectory.svg`) | `#0B1E3F` | `#FFFFFF` |
| Camera (`2-camera.svg`) | amber `#FFA62B`, side `#D98D25`, image plane `#FFE9CA` | same |
| Keyframes (`3-keyframes.svg`) | blue `#5FB4F0`, side `#3B8FD0`, image plane `#CDEBFF` | same |

`dark/` holds the two layers whose colour changes, already in the dark colours.

## Set up in Icon Composer

1. **File → New.** Save it as `PhoneVIO.icon`.
2. **Drag in the layers, each as its own group**, so the sidebar reads from top (front) to bottom (back):
   1. `2-camera.svg`
   2. `3-keyframes.svg`
   3. `1-trajectory.svg`
   4. `0-dots.svg`

   The camera must be above the trajectory: the line runs a little way under the camera.
3. **Dot grid flat:** select the `0-dots` group and turn **Liquid Glass off** for it (no highlights,
   no shadow), so the dots stay a plain printed grid.
4. **Background, light:** select the icon itself (top entry in the sidebar), set **Fill → Solid**, colour `#EAF0F7`.
5. **Switch the canvas preview to Dark.** In the inspector, set the **Color** pop-up to the dark
   appearance (not *All*), so the following changes apply to dark mode only:
   - icon itself: **Fill → Solid** `#0B1E3F`
   - `1-trajectory` layer: **Fill → Solid** `#FFFFFF`
   - `0-dots` layer: **Fill → Solid** `#315880`

   (If your Icon Composer version lets you swap the image per appearance instead, use the files in `dark/`.)
6. **Check all appearances:** Default (light), Dark, and the tinted/clear ones. Leave tinted on automatic;
   just check that the P, the keyframes and the camera can still be told apart.
7. **Into Xcode:** drag `PhoneVIO.icon` into the project (target membership: the app), then in the
   target's **General → App Icons**, enter `PhoneVIO` as the App Icon name.

## Regenerate

From `design/AppIcon/`:

    python3 make_icon_p4.py final "taper+kf" 0.08,0.50

The last argument gives the keyframe positions as fractions of the path length. Colours, dot grid and
camera angles are constants at the top of the camera/colour section of the script (`APPEARANCE`,
`AMBER`, `DOT_STEP`, `DOT_R`, `ROLL`, `YAW`). Earlier versions are in `../explorations/`.
