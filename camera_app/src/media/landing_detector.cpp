#include "camera_app/landing.h"
#include <algorithm>
#include <cmath>

bool ca_landing_project(float x, float y, unsigned width, unsigned height,
                        const ca_tracking_pose &p, float vehicle_yaw, float &ax, float &ay)
{
    if(!width || !height || !p.valid || !std::isfinite(x) || !std::isfinite(y) ||
       !std::isfinite(p.roll) || !std::isfinite(p.pitch) || !std::isfinite(p.yaw) ||
       !std::isfinite(vehicle_yaw) || !(p.hfov>0 && p.hfov<3.1f)) return false;
    // Same pinhole model and Rz(yaw)*Ry(pitch)*Rx(roll) as tracking_dlib.cpp.
    const float scale=2*std::tan(p.hfov*.5f)/width;
    const float right=(x-width*.5f)*scale, down=(y-height*.5f)*scale;
    const float cr=std::cos(p.roll), sr=std::sin(p.roll);
    const float cp=std::cos(p.pitch), sp=std::sin(p.pitch);
    // Rz(-vehicle_yaw)*Rz(earth_yaw) gives the heading-aligned level frame.
    const float cy=std::cos(p.yaw-vehicle_yaw), sy=std::sin(p.yaw-vehicle_yaw);
    const float ry=cr*right-sr*down, rz=sr*right+cr*down;
    const float px=cp+sp*rz, z=-sp+cp*rz;
    const float fx=cy*px-sy*ry, fy=sy*px+cy*ry;
    if(!(z>0) || !std::isfinite(z)) return false;
    ax=std::atan2(fy,z); ay=std::atan2(-fx,z);
    return std::isfinite(ax) && std::isfinite(ay);
}

#ifdef CA_HAVE_APRILTAG
extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
}
#include <new>
unsigned ca_landing_dbg_raw=0; float ca_landing_dbg_cx=0, ca_landing_dbg_cy=0; // DEBUG
struct ca_landing_detector {
    apriltag_family_t *family=nullptr;
    apriltag_detector_t *detector=nullptr;
};
ca_landing_detector *ca_landing_create()
{
    auto *d=new(std::nothrow) ca_landing_detector;
    if(!d) return nullptr;
    d->family=tag36h11_create(); d->detector=apriltag_detector_create();
    if(!d->family || !d->detector) { ca_landing_destroy(d); return nullptr; }
    apriltag_detector_add_family(d->detector,d->family);
    d->detector->quad_decimate=1; d->detector->nthreads=1;
    return d;
}
void ca_landing_destroy(ca_landing_detector *d)
{
    if(!d) return;
    if(d->detector) apriltag_detector_destroy(d->detector);
    if(d->family) tag36h11_destroy(d->family);
    delete d;
}
bool ca_landing_detect(ca_landing_detector *d, const ca_tracking_frame &f,
                       const ca_tracking_pose &pose, float vehicle_yaw, int id, float tag_size_m,
                       ca_landing_result &result)
{
    result={};
    if(!d || !pose.valid || !f.timestamp_ms || f.width<16 || f.height<16 ||
       f.width>CA_TRACK_WIDTH || f.height>CA_TRACK_HEIGHT) return false;
    image_u8_t image={int(f.width),int(f.height),int(f.width),const_cast<uint8_t *>(f.pixels)};
    zarray_t *found=apriltag_detector_detect(d->detector,&image);
    apriltag_detection_t *best=nullptr;
    double largest=-1;
    for(int i=0;i<zarray_size(found);++i) {
        apriltag_detection_t *tag; zarray_get(found,i,&tag);
        if(id>=0 && tag->id!=id) continue;
        double area=0;
        for(int j=0;j<4;++j) area+=tag->p[j][0]*tag->p[(j+1)%4][1]-tag->p[j][1]*tag->p[(j+1)%4][0];
        if(std::abs(area)>largest) { largest=std::abs(area); best=tag; }
    }
    if(best) { ca_landing_dbg_raw++; ca_landing_dbg_cx=best->c[0]; ca_landing_dbg_cy=best->c[1]; } // DEBUG
    bool ok=false;
    if(best && ca_landing_project(best->c[0],best->c[1],f.width,f.height,pose,vehicle_yaw,
                                 result.angle_x,result.angle_y)) {
        double left=best->p[0][0], right=left, top=best->p[0][1], bottom=top;
        for(int j=1;j<4;++j) {
            left=std::min(left,best->p[j][0]); right=std::max(right,best->p[j][0]);
            top=std::min(top,best->p[j][1]); bottom=std::max(bottom,best->p[j][1]);
        }
        const double scale=2*std::tan(pose.hfov*.5)/f.width;
        result.size_x=std::atan((right-f.width*.5)*scale)-std::atan((left-f.width*.5)*scale);
        result.size_y=std::atan((bottom-f.height*.5)*scale)-std::atan((top-f.height*.5)*scale);
        if(tag_size_m>0) {
            const double focal_px=(f.width*.5)/std::tan(pose.hfov*.5);
            double edges[4];
            for(int j=0;j<4;++j)
                edges[j]=std::hypot(best->p[j][0]-best->p[(j+1)%4][0],
                                    best->p[j][1]-best->p[(j+1)%4][1]);
            std::sort(edges,edges+4);
            const double edge_px=(edges[2]+edges[3])*.5;
            if(edge_px>0) {
                const double z=focal_px*tag_size_m/edge_px;
                const double dx=(best->c[0]-f.width*.5)/focal_px;
                const double dy=(best->c[1]-f.height*.5)/focal_px;
                const float distance=z*std::sqrt(1+dx*dx+dy*dy);
                if(std::isfinite(distance) && distance>0) result.distance_m=distance;
            }
        }
        result.timestamp_ms=f.timestamp_ms; result.tag_id=best->id; ok=true;
    }
    apriltag_detections_destroy(found);
    return ok;
}
#endif
