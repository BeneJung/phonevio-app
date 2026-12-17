/*
 * A plain C interface to ORB-SLAM3, so that it can be called from Swift (or anything else)
 * without seeing its C++ headers. One system at a time is the intended use.
 *
 * Times are in seconds. The pose returned by orbslam3_track is that of the camera in
 * ORB-SLAM3's world at that moment: position and the quaternion (x, y, z, w) that turns
 * camera coordinates into world coordinates; camera axes x right, y down, z forward.
 * The saved trajectory and orbslam3_map_points use another frame, the one of ORB-SLAM3's
 * own output files: it starts at the first keyframe, and with the IMU the poses are those
 * of the device (IMU), not of the camera.
 */
#ifndef ORBSLAM3_C_H
#define ORBSLAM3_C_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct orbslam3_system orbslam3_system;

enum { ORBSLAM3_MONOCULAR = 0, ORBSLAM3_IMU_MONOCULAR = 3 };

/* Tracking states, as ORB-SLAM3 numbers them. */
enum {
    ORBSLAM3_NOT_READY = -1, ORBSLAM3_NO_IMAGES = 0, ORBSLAM3_NOT_INITIALIZED = 1, ORBSLAM3_OK = 2,
    ORBSLAM3_RECENTLY_LOST = 3, ORBSLAM3_LOST = 4, ORBSLAM3_OK_KLT = 5
};

/* Loads the vocabulary (text file, or the binary form written by orbslam3_convert_vocabulary)
 * and the settings (YAML, as ORB-SLAM3 reads them) and starts the system's threads.
 * Returns NULL if either file cannot be read. */
orbslam3_system* orbslam3_create(const char* vocabulary_path, const char* settings_path, int sensor);

/* One frame. `gray`: 8 bit, `height` rows of `stride` bytes. `imu`: the `n_imu` samples
 * since the previous frame, each as 7 numbers: time, accelerometer x y z [m/s^2, specific
 * force], gyro x y z [rad/s]; ignored for ORBSLAM3_MONOCULAR. `pose` (7 numbers: x y z,
 * qx qy qz qw) is filled if not NULL and the frame was located. Returns the tracking state. */
int orbslam3_track(orbslam3_system* system, const unsigned char* gray, int width, int height, int stride,
                   double time, const double* imu, int n_imu, float* pose);

/* The points of the map the trajectory is saved for (the one with the most keyframes), in
 * the frame that trajectory is written in: up to `capacity` points as x y z each; returns
 * how many there are in all. Call after orbslam3_shutdown for the final map. */
int orbslam3_map_points(orbslam3_system* system, float* xyz, int capacity);

/* Number of maps started so far, and keyframes in the current one. */
int orbslam3_map_count(orbslam3_system* system);
int orbslam3_keyframe_count(orbslam3_system* system);

/* Stops the threads and waits until they have (up to 5 s). Call before saving the trajectory. */
void orbslam3_shutdown(orbslam3_system* system);

/* Writes the trajectory of all frames, and of the keyframes, as ORB-SLAM3's examples do:
 * time [ns] x y z qx qy qz qw per line. Either path may be NULL. Returns 0 if written,
 * 2 if no map was ever built (nothing is written then). */
int orbslam3_save_trajectory(orbslam3_system* system, const char* frames_path, const char* keyframes_path);

/* Shuts down if that was not done and, if ORB-SLAM3's threads have come to rest, frees the
 * vocabulary, the keyframes and the map points (about half of what a run holds; the rest,
 * mostly maps that were cleared on the way, stays). Nothing of the system may be used afterwards. */
void orbslam3_destroy(orbslam3_system* system);

/* Reads the text vocabulary and writes it in a binary form that loads in a fraction of the
 * time and is a third of the size. Returns 0 if written. */
int orbslam3_convert_vocabulary(const char* text_path, const char* binary_path);

/* ---- For the Swift port of ORB-SLAM3 (OrbSlamSwift in the app); api/orbcv.cpp ----
 * Images are 8-bit grey, `height` rows of `stride` bytes. */

/* OpenCV's image operations, exactly as ORB-SLAM3 calls them, so that the port computes the
 * same pixels. cv::resize with INTER_LINEAR: */
void orbcv_resize_linear(const unsigned char* src, int src_width, int src_height, int src_stride,
                         unsigned char* dst, int dst_width, int dst_height, int dst_stride);
/* cv::GaussianBlur, 7 x 7, sigma 2, BORDER_REFLECT_101; src and dst may not overlap: */
void orbcv_gaussian_blur7(const unsigned char* src, unsigned char* dst, int width, int height,
                          int src_stride, int dst_stride);
/* cv::FAST with non-maximum suppression (type 9_16) on the whole image given: up to
 * `capacity` corners as x, y, response; returns how many there are in all. */
int orbcv_fast(const unsigned char* gray, int width, int height, int stride, int threshold,
               float* xyr, int capacity);
/* cv::fastAtan2: degrees in [0, 360). */
float orbcv_fast_atan2(float y, float x);

/* ORB-SLAM3's own ORBextractor on one image, as a monocular frame calls it with the given
 * lapping area (0, 1000 there). For checking the port against the original only. Fills up to
 * `capacity` keypoints, each as 6 floats (x, y, angle [deg], octave, response, size) and 32
 * descriptor bytes, in ORB-SLAM3's order; returns how many there are in all. */
int orbslam3_extract_orb(const unsigned char* gray, int width, int height, int stride,
                         int n_features, float scale_factor, int n_levels, int ini_fast, int min_fast,
                         int lap_x0, int lap_x1, float* keypoints, unsigned char* descriptors,
                         int capacity);

#ifdef __cplusplus
}
#endif
#endif
