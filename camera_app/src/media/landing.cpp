#include "camera_app/landing.h"
#ifdef CA_HAVE_APRILTAG
#include "camera_app/APC_Media_Backend.h"
#include "camera_app/backend.h"
#include "camera_app/metadata.h"
#include <algorithm>
#include <cmath>
#include <unistd.h>

static uint64_t landing_ms()
{
    timespec t{}; clock_gettime(CLOCK_MONOTONIC,&t);
    return uint64_t(t.tv_sec)*1000+t.tv_nsec/1000000;
}
void APC_Landing::close()
{
    if(_running) {
        { APC_LockGuard guard(_lock); _quit=true; }
        pthread_join(_thread,nullptr); _running=false;
    }
    ca_landing_destroy(_detector); _detector=nullptr; _media=nullptr;
    _pending=false; _poses={}; _vehicle={}; _pose_ms=0;
}
void APC_Landing::update(APC_Media_Backend *media, ca_backend *gimbal, float hfov,
                         const ca_landing_config &config)
{
    if(_running && (!config.enabled || media!=_media || config.tag_id!=_config.tag_id ||
                    config.rate_hz!=_config.rate_hz)) close();
    if(!config.enabled || !media || !media->tracking_available()) return;
    if(!_running) {
        if(_lock.error()) return;
        _detector=ca_landing_create();
        if(!_detector) return;
        _media=media; _config=config; _quit=false;
        if(pthread_create(&_thread,nullptr,[](void *p)->void* {
            static_cast<APC_Landing *>(p)->run(); return nullptr;
        },this)) { close(); return; }
        _running=true;
    }
    const uint64_t now=landing_ms();
    if(now-_pose_ms<50) return;
    _pose_ms=now;
    ca_gimbal_attitude a{};
    ca_metadata m{}; ca_metadata_snapshot(&m);
    (void)ca_backend_request_gimbal_attitude(gimbal);
    if(!ca_backend_gimbal_attitude(gimbal,&a) || now<a.timestamp_ms || now-a.timestamp_ms>=250 ||
       !m.have_vehicle_attitude || m.vehicle_attitude_age_ms>=250 ||
       !std::isfinite(m.vehicle_yaw_rad) || !std::isfinite(m.vehicle_yaw_rate_rad_s)) return;
    const float vehicle=m.vehicle_yaw_rad+m.vehicle_yaw_rate_rad_s*
        (int64_t(a.timestamp_ms)-int64_t(now)+m.vehicle_attitude_age_ms)*.001f;
    ca_tracking_pose p{a.roll_rad,a.pitch_rad,a.yaw_rad+vehicle,hfov*.01745329252f,true};
    if(!std::isfinite(p.roll) || !std::isfinite(p.pitch) || !std::isfinite(p.yaw) ||
       !(p.hfov>0 && p.hfov<3.1f)) return;
    APC_LockGuard guard(_lock);
    _poses.add(a.timestamp_ms,p);
    _vehicle.add(a.timestamp_ms,{0,0,vehicle,p.hfov,true});
}
bool APC_Landing::poll(ca_landing_result &result)
{
    APC_LockGuard guard(_lock);
    if(!_pending) return false;
    result=_result; _pending=false; return true;
}
void APC_Landing::run()
{
    ca_tracking_frame frame;
    uint64_t last=0;
    const unsigned period=(1000+std::clamp(_config.rate_hz,1U,15U)-1)/std::clamp(_config.rate_hz,1U,15U);
    for(;;) {
        { APC_LockGuard guard(_lock); if(_quit) return; }
        const uint64_t began=landing_ms();
        if(_media->tracking_frame(frame) && frame.timestamp_ms!=last &&
           frame.timestamp_ms<=began+250 && began<=frame.timestamp_ms+250) {
            ca_tracking_pose pose, vehicle;
            { APC_LockGuard guard(_lock); pose=_poses.at(frame.timestamp_ms); vehicle=_vehicle.at(frame.timestamp_ms); }
            last=frame.timestamp_ms;
            ca_landing_result result;
            const bool ok=vehicle.valid && ca_landing_detect(_detector,frame,pose,vehicle.yaw,_config.tag_id,result);
            APC_LockGuard guard(_lock);
            _pending=ok; if(ok) _result=result;
        }
        const uint64_t elapsed=landing_ms()-began;
        if(elapsed<period) usleep((period-elapsed)*1000);
    }
}
#endif
