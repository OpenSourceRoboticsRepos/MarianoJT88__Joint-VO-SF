// Headless TUM RGB-D runner (replication driver, not upstream code).
// Replaces main_vo_sf_datasets.cpp, which needs MRPT .rawlog versions of the TUM sequences
// and a GUI. Reads the original TUM folder layout (rgb.txt, depth.txt, groundtruth.txt, png),
// feeds the solver exactly like Datasets::loadFrameAndPoseFromDataset (VGA -> QVGA by taking every
// 2nd pixel, image flipped in both axes, depth in meters, max 6 m), initializes the pose with the
// ground truth and writes the trajectory in TUM format.
// Usage: VO-SF-TUM <seq_dir> <out_traj.txt> [max_frames] [viz_frame] [viz_png]
#include <joint_vo_sf.h>
#include "viz_helpers.h"
#include <fstream>
#include <sstream>
#include <vector>

using namespace std;
struct Stamped { double t; string f; };

static vector<Stamped> readList(const string &fn)
{
    vector<Stamped> v; ifstream f(fn.c_str()); string line;
    while (getline(f, line)) { if (line.empty() || line[0] == '#') continue; istringstream ss(line); Stamped s; ss >> s.t >> s.f; v.push_back(s); }
    return v;
}

static void writePose(ofstream &o, double t, const mrpt::poses::CPose3D &p)
{
    mrpt::math::CQuaternionDouble q; p.getAsQuaternion(q);
    char aux[40]; sprintf(aux, "%.6f", t);
    o << aux << " " << p.x() << " " << p.y() << " " << p.z() << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.r() << "\n";
}

int main(int argc, char **argv)
{
    if (argc < 3) { printf("usage: %s <seq_dir> <out.txt> [max_frames] [viz_frame] [viz_png]\n", argv[0]); return 2; }
    string dir = argv[1]; if (dir.back() != '/') dir += '/';
    const int max_frames = argc > 3 ? atoi(argv[3]) : 0;
    const int viz_frame = argc > 4 ? atoi(argv[4]) : -1;
    const string viz_png = argc > 5 ? argv[5] : "tum_sceneflow.png";
    const unsigned int ds = 2;
    VO_SF cf(ds);

    // associate rgb/depth (nearest, < 20 ms)
    vector<Stamped> rgb = readList(dir + "rgb.txt"), dep = readList(dir + "depth.txt");
    vector<pair<Stamped, Stamped> > frames;
    size_t j = 0;
    for (size_t i = 0; i < rgb.size(); i++)
    {
        while (j + 1 < dep.size() && fabs(dep[j + 1].t - rgb[i].t) < fabs(dep[j].t - rgb[i].t)) j++;
        if (j < dep.size() && fabs(dep[j].t - rgb[i].t) < 0.02) frames.push_back(make_pair(rgb[i], dep[j]));
    }
    // ground truth
    vector<vector<double> > gt; { ifstream f((dir + "groundtruth.txt").c_str()); string line;
        while (getline(f, line)) { if (line.empty() || line[0] == '#') continue; istringstream ss(line); vector<double> r(8); for (int k = 0; k < 8; k++) ss >> r[k]; gt.push_back(r); } }
    printf("[tum] %zu associated frames, %zu gt poses\n", frames.size(), gt.size());
    if (frames.empty() || gt.empty()) return 1;

    mrpt::poses::CPose3D transf(0, 0, 0, 0.5 * M_PI, -0.5 * M_PI, 0), tinv;   // same as datasets.cpp
    tinv.inverseComposeFrom(mrpt::poses::CPose3D(), transf);

    auto load = [&](size_t k) {
        cv::Mat col = cv::imread(dir + frames[k].first.f, CV_LOAD_IMAGE_GRAYSCALE);
        cv::Mat d = cv::imread(dir + frames[k].second.f, -1);
        const unsigned int H = d.rows, W = d.cols, rows = H / ds, cols = W / ds;
        for (unsigned int jj = 0; jj < cols; jj++)
            for (unsigned int ii = 0; ii < rows; ii++)
            {
                cf.intensity_wf(ii, jj) = col.at<unsigned char>(H - ds * ii - 1, W - ds * jj - 1) / 255.f;
                const float z = d.at<unsigned short>(H - ds * ii - 1, W - ds * jj - 1) / 5000.f;
                cf.depth_wf(ii, jj) = z < 6.f ? z : 0.f;
            }
    };

    // initial pose from the closest gt sample (as Datasets does)
    const double t0 = frames[0].first.t; size_t g = 0;
    while (g + 1 < gt.size() && fabs(gt[g + 1][0] - t0) < fabs(gt[g][0] - t0)) g++;
    mrpt::math::CQuaternionDouble q0(gt[g][7], gt[g][4], gt[g][5], gt[g][6]);
    mrpt::poses::CPose3D gt0(q0, gt[g][1], gt[g][2], gt[g][3]);
    cf.cam_pose = gt0 + transf; cf.cam_oldpose = cf.cam_pose;

    ofstream out(argv[2]), out_up((string(argv[2]) + ".upstream_format.txt").c_str());
    load(0); cf.createImagePyramid();
    writePose(out, frames[0].first.t, cf.cam_pose + tinv);
    const size_t N = max_frames > 0 ? min((size_t)max_frames, frames.size()) : frames.size();
    mrpt::utils::CTicTac clk; double total = 0.0;
    for (size_t k = 1; k < N; k++)
    {
        load(k);
        clk.Tic();
        cf.run_VO_SF(true);
        total += clk.Tac();
        cf.createImagesOfSegmentations();
        writePose(out, frames[k].first.t, cf.cam_pose + tinv);
        {   // upstream Datasets::writeTrajectoryFile, verbatim logic
            mrpt::math::CQuaternionDouble quat; mrpt::poses::CPose3D auxpose = cf.cam_pose - transf; auxpose.getAsQuaternion(quat);
            char aux[24]; sprintf(aux, "%.04f", frames[k].first.t);
            out_up << aux << " " << cf.cam_pose[0] << " " << cf.cam_pose[1] << " " << cf.cam_pose[2] << " " << quat(2) << " " << quat(3) << " " << -quat(1) << " " << -quat(0) << "\n";
        }
        if ((int)k == viz_frame)
        {
            SFStats st = sceneFlowPanel(cf, viz_png, true);
            printf("\n[tum] frame %zu: moving-pixel fraction %.3f, mean |SF| %.4f m -> %s\n", k, st.dyn_frac, st.mean_flow, viz_png.c_str());
        }
    }
    printf("\n[tum] processed %zu frames, mean solver time %.1f ms/frame\n", N, 1000.0 * total / (N - 1));
    return 0;
}
