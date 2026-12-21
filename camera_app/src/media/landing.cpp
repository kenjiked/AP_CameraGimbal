#include "camera_app/landing.h"
#ifdef CA_HAVE_APRILTAG
#include "camera_app/APC_Media_Backend.h"
#include "camera_app/backend.h"
#include "camera_app/metadata.h"
#include <algorithm>
#include <cmath>
#include <unistd.h>
#include "camera_app/log.h"
extern unsigned ca_landing_dbg_raw; extern float ca_landing_dbg_cx, ca_landing_dbg_cy; // DEBUG
static unsigned dbg_updates, dbg_pose_ok, dbg_no_gimbal, dbg_no_vehicle;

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
                    config.rate_hz!=_config.rate_hz || config.tag_size_mm!=_config.tag_size_mm)) close();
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
    _pose_ms=now; dbg_updates++;
    ca_gimbal_attitude a{};
    ca_metadata m{}; ca_metadata_snapshot(&m);
    (void)ca_backend_request_gimbal_attitude(gimbal);
    const bool gimbal_ok=ca_backend_gimbal_attitude(gimbal,&a) && now>=a.timestamp_ms && now-a.timestamp_ms<250;
    const bool vehicle_ok=m.have_vehicle_attitude && m.vehicle_attitude_age_ms<250 &&
       std::isfinite(m.vehicle_yaw_rad) && std::isfinite(m.vehicle_yaw_rate_rad_s);
    if(!gimbal_ok) dbg_no_gimbal++;
    if(!vehicle_ok) dbg_no_vehicle++;
    if(!gimbal_ok || !vehicle_ok) return;
    dbg_pose_ok++;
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
    float dbg_distance=0;
    uint64_t last=0, dbg_last=landing_ms(); unsigned dbg_frames=0, dbg_stale=0, dbg_ok=0, dbg_novalid=0;
    ca_log("landing: worker started tag_id=%d rate=%u", _config.tag_id, _config.rate_hz);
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
            dbg_frames++; if(!vehicle.valid || !pose.valid) dbg_novalid++;
            ca_tracking_pose dbg_pose=pose; if(!dbg_pose.valid) { dbg_pose={0,-1.5f,0,0.95f,true}; }
            const bool ok=ca_landing_detect(_detector,frame,dbg_pose,vehicle.valid?vehicle.yaw:0,_config.tag_id,_config.tag_size_mm*0.001f,result) && vehicle.valid && pose.valid;
            if(ok) { dbg_ok++; dbg_distance=result.distance_m; }
            APC_LockGuard guard(_lock);
            _pending=ok; if(ok) _result=result;
        }
        else if(_media->tracking_frame(frame)) dbg_stale++;
        if(landing_ms()-dbg_last>=3000) {
            ca_log("landing: frames=%u stale=%u raw_tags=%u c=(%.0f,%.0f) ok=%u pose_invalid=%u | updates=%u pose_ok=%u no_gimbal=%u no_vehicle=%u frame=%ux%u dist=%.2f",
                   dbg_frames,dbg_stale,ca_landing_dbg_raw,ca_landing_dbg_cx,ca_landing_dbg_cy,dbg_ok,dbg_novalid,dbg_updates,dbg_pose_ok,dbg_no_gimbal,dbg_no_vehicle,frame.width,frame.height,dbg_distance);
            dbg_last=landing_ms();
        }
        const uint64_t elapsed=landing_ms()-began;
        if(elapsed<period) usleep((period-elapsed)*1000);
    }
}
#endif
