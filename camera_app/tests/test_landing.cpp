#include "camera_app/landing.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <algorithm>
#ifdef CA_HAVE_APRILTAG
extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
}
#include "camera_app/backend.h"
#include "camera_app/metadata.h"
#include "test_media_backend.h"
#include <atomic>
#include <unistd.h>
#endif
constexpr float pi=3.14159265358979323846f;
static void near(float a,float b) { assert(std::abs(a-b)<.3f*pi/180); }
static void geometry()
{
    float ax=0,ay=0;
    ca_tracking_pose p{0,-pi/2,pi/6,pi/2,true};
    assert(ca_landing_project(192,144,320,240,p,pi/6,ax,ay));
    near(ax,std::atan(.2f)); near(ay,std::atan(.15f));
    // At nadir, roll rotates image right/down offsets in the horizontal plane.
    p.roll=pi/4;
    assert(ca_landing_project(192,144,320,240,p,pi/6,ax,ay));
    near(ax,std::atan((.2f-.15f)/std::sqrt(2.f)));
    near(ay,std::atan((.2f+.15f)/std::sqrt(2.f)));
    // Relative heading +90: forward=-image-right, right=-image-down.
    p.roll=0; p.yaw+=pi/2;
    assert(ca_landing_project(192,144,320,240,p,pi/6,ax,ay));
    near(ax,std::atan(-.15f)); near(ay,std::atan(.2f));
    p={pi/6,-pi/4,pi/6,pi/2,true};
    assert(ca_landing_project(160,120,320,240,p,pi/6,ax,ay));
    near(ax,0); near(ay,-pi/4);
    // Oblique pitch with non-zero roll, independently evaluated stepwise.
    assert(ca_landing_project(192,144,320,240,p,pi/6,ax,ay));
    const float r=.2f*std::cos(pi/6)-.15f*std::sin(pi/6);
    const float d=.2f*std::sin(pi/6)+.15f*std::cos(pi/6);
    near(ax,std::atan2(r,(1+d)/std::sqrt(2.f)));
    near(ay,std::atan2(-(1-d),1+d));
    p.pitch=pi/2;
    assert(!ca_landing_project(160,120,320,240,p,pi/6,ax,ay));
    p.valid=false;
    assert(!ca_landing_project(160,120,320,240,p,pi/6,ax,ay));
    p.valid=true;
    assert(!ca_landing_project(160,120,320,240,p,NAN,ax,ay));
}
#ifdef CA_HAVE_APRILTAG
// Draw directly from the family code and bit-coordinate table, with a white margin.
static void draw(ca_tracking_frame &f, apriltag_family_t *family, int id, int x, int y, int cell)
{
    const int border=(family->total_width-family->width_at_border)/2;
    for(int row=0;row<family->total_width;++row) for(int col=0;col<family->total_width;++col) {
        bool white=row<border || col<border || row>=family->total_width-border || col>=family->total_width-border;
        for(unsigned bit=0;bit<family->nbits;++bit)
            if(col==int(family->bit_x[bit])+border && row==int(family->bit_y[bit])+border)
                white=(family->codes[id]>>(family->nbits-1-bit))&1;
        for(int dy=0;dy<cell;++dy) for(int dx=0;dx<cell;++dx)
            f.pixels[(y+row*cell+dy)*f.width+x+col*cell+dx]=white?255:0;
    }
}
static void detector()
{
    auto *family=tag36h11_create();
    auto *d=ca_landing_create(); assert(d);
    ca_tracking_frame f; f.width=320; f.height=240; f.timestamp_ms=12345;
    std::fill_n(f.pixels,f.width*f.height,255);
    // 60px tag tile centred at (192,144): +32 right, +24 down.
    draw(f,family,0,162,114,6);
    ca_tracking_pose p{0,-pi/2,pi/6,pi/2,true};
    ca_landing_result r;
    assert(ca_landing_detect(d,f,p,pi/6,-1,0,r));
    assert(r.tag_id==0 && r.timestamp_ms==f.timestamp_ms);
    near(r.angle_x,std::atan(.2f)); near(r.angle_y,std::atan(.15f));
    near(r.size_x,std::atan((216.f-160)/160)-std::atan((168.f-160)/160));
    near(r.size_y,std::atan((168.f-120)/160)-std::atan((120.f-120)/160));
    assert(r.distance_m==0);
    // Black square is 48px wide, focal length 160px, centre offset (+32,+24).
    assert(ca_landing_detect(d,f,p,pi/6,0,.24f,r));
    const float expected=160.f*.24f/48*std::sqrt(1+.2f*.2f+.15f*.15f);
    assert(r.distance_m>0 && std::abs(r.distance_m-expected)<expected*.1f);
    const float distance=r.distance_m;
    assert(ca_landing_detect(d,f,p,pi/6,0,.48f,r));
    assert(std::abs(r.distance_m-2*distance)<2*distance*.01f);
    assert(ca_landing_detect(d,f,p,pi/6,0,0,r));
    assert(r.distance_m==0);
    assert(!ca_landing_detect(d,f,p,pi/6,1,0,r));
    draw(f,family,1,25,25,4);
    assert(ca_landing_detect(d,f,p,pi/6,-1,0,r) && r.tag_id==0);
    assert(ca_landing_detect(d,f,p,pi/6,1,0,r) && r.tag_id==1);
    std::fill_n(f.pixels,f.width*f.height,255);
    assert(!ca_landing_detect(d,f,p,pi/6,-1,0,r));
    assert(r.timestamp_ms==0);
    ca_landing_destroy(d); tag36h11_destroy(family);
}
static bool have_vehicle=false;
static uint64_t now_ms()
{
    timespec t{}; clock_gettime(CLOCK_MONOTONIC,&t);
    return uint64_t(t.tv_sec)*1000+t.tv_nsec/1000000;
}
void ca_metadata_snapshot(ca_metadata *m)
{
    *m={}; m->have_vehicle_attitude=have_vehicle; m->vehicle_yaw_rad=pi/6;
}
bool ca_backend_gimbal_attitude(const ca_backend *, ca_gimbal_attitude *a)
{
    *a={}; a->pitch_rad=-pi/2; a->timestamp_ms=now_ms(); return true;
}
int ca_backend_request_gimbal_attitude(ca_backend *) { return 0; }
class LandingBackend final : public TestMediaBackend {
public:
    ca_tracking_frame image;
    std::atomic<unsigned> reads{0};
    bool tracking_available() const override { return true; }
    bool tracking_frame(ca_tracking_frame &f) override {
        f=image; f.timestamp_ms=now_ms(); ++reads; return true;
    }
};
static void worker()
{
    auto *media=new LandingBackend;
    auto *family=tag36h11_create();
    media->image.width=320; media->image.height=240;
    std::fill_n(media->image.pixels,320*240,255);
    draw(media->image,family,0,162,114,6);
    tag36h11_destroy(family);
    APC_Landing landing;
    ca_landing_config config{true,0,15,0};
    ca_landing_result r;
    // Frames flow without starting an image tracker, but no vehicle yaw means no output.
    for(unsigned i=0;i<15;++i) {
        landing.update(media,nullptr,90,config); usleep(20000);
        assert(!landing.poll(r));
    }
    assert(landing.available() && media->reads>0);
    have_vehicle=true;
    bool seen=false;
    for(unsigned i=0;i<50 && !seen;++i) {
        landing.update(media,nullptr,90,config); usleep(20000);
        seen=landing.poll(r);
    }
    assert(seen && r.tag_id==0);
    near(r.angle_x,std::atan(.2f)); near(r.angle_y,std::atan(.15f));
    // Closing joins the reader before its backend can be destroyed.
    config.enabled=false;
    landing.update(media,nullptr,90,config);
    assert(!landing.available() && !landing.poll(r));
    const unsigned reads=media->reads;
    usleep(80000); assert(media->reads==reads);
    delete media;
    landing.close();
}

#endif
int main()
{
    geometry();
#ifdef CA_HAVE_APRILTAG
    detector();
    worker();
    std::puts("landing geometry, synthetic AprilTag and worker lifecycle tests passed");
#else
    APC_Landing disabled; ca_landing_result result;
    assert(!disabled.available() && !disabled.poll(result));
    std::puts("landing geometry and disabled stub tests passed");
#endif
}
