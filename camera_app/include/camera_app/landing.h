#pragma once
#include "camera_app/image_tracker.h"
#include "camera_app/config.h"

struct ca_landing_result {
    uint64_t timestamp_ms=0;
    int tag_id=0;
    float distance_m=0; // 0 = unknown
    float angle_x=0, angle_y=0, size_x=0, size_y=0;
};
// Pixel coordinates use image edges (centre = width/2,height/2), as in tracking.
bool ca_landing_project(float x, float y, unsigned width, unsigned height,
                        const ca_tracking_pose &pose, float vehicle_yaw,
                        float &angle_x, float &angle_y);

#ifdef CA_HAVE_APRILTAG
#include "camera_app/tracking_pose.h"
#include "apcam/APC_Resource.h"
class APC_Media_Backend;
struct ca_backend;
struct ca_landing_detector;
ca_landing_detector *ca_landing_create();
void ca_landing_destroy(ca_landing_detector *);
bool ca_landing_detect(ca_landing_detector *, const ca_tracking_frame &,
                       const ca_tracking_pose &, float vehicle_yaw, int tag_id, float tag_size_m,
                       ca_landing_result &);

class APC_Landing {
public:
    ~APC_Landing() { close(); }
    void close();
    void update(APC_Media_Backend *, ca_backend *, float hfov_deg, const ca_landing_config &);
    bool available() const { return _running; }
    bool poll(ca_landing_result &);
private:
    void run();
    APC_Media_Backend *_media=nullptr;
    ca_landing_detector *_detector=nullptr;
    APC_Mutex _lock;
    pthread_t _thread{};
    bool _running=false, _quit=false, _pending=false;
    ca_landing_config _config{};
    uint64_t _pose_ms=0;
    ca_tracking_pose_history _poses, _vehicle;
    ca_landing_result _result{};
};
#else
// Disabled builds have no worker, dependency, or link-time requirements.
class APC_Landing {
public:
    void close() {}
    bool available() const { return false; }
    bool poll(ca_landing_result &) { return false; }
};
#endif
