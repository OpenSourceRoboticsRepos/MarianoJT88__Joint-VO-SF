// Headless version of main_vo_sf_imagepair.cpp (replication driver, not upstream code).
// Usage: VO-SF-ImagePair-Headless <dir_with_color0/1_depth0/1/> <out_dir/>
#include <string.h>
#include <joint_vo_sf.h>
#include "viz_helpers.h"

int main(int argc, char **argv)
{
    if (argc < 3) { printf("usage: %s <image_dir/> <out_dir/>\n", argv[0]); return 2; }
    std::string dir = argv[1], out = argv[2];
    if (dir.back() != '/') dir += '/';
    if (out.back() != '/') out += '/';
    const unsigned int res_factor = 2;
    VO_SF cf(res_factor);
    cf.loadImagePairFromFiles(dir, res_factor);
    cf.run_VO_SF(false);
    cf.createImagesOfSegmentations();
    cf.saveFlowAndSegmToFile(out);     // ClusterFlow.xml, Segmentation_backg_color.png, Segmentation_kmeans.png
    SFStats st = sceneFlowPanel(cf, out + "sceneflow_panel.png", false);
    int ndyn = 0, nstat = 0;
    for (int l = 0; l < NUM_LABELS; l++) { if (cf.b_segm[l] > 0.5f) ndyn++; else nstat++; }
    printf("\n[pair] odometry twist (vx vy vz wx wy wz) = %.4f %.4f %.4f %.4f %.4f %.4f\n",
           cf.twist_odometry(0), cf.twist_odometry(1), cf.twist_odometry(2), cf.twist_odometry(3), cf.twist_odometry(4), cf.twist_odometry(5));
    printf("[pair] clusters: %d static, %d dynamic; valid px %d; moving-pixel fraction %.3f; mean |SF| %.4f m; max |SF| %.4f m\n",
           nstat, ndyn, st.valid, st.dyn_frac, st.mean_flow, st.max_flow);
    const bool ok = st.valid > 1000 && std::isfinite(st.mean_flow);
    printf("[pair] %s\n", ok ? "OK" : "BAD");
    return ok ? 0 : 1;
}
