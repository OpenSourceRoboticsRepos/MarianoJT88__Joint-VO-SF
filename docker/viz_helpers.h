// Headless visualization helpers for the replication drivers (not upstream code).
#pragma once
#include <joint_vo_sf.h>
#include <opencv2/opencv.hpp>
#include <cmath>
#include <cstdio>
#include <string>

// Stats + a 2x2 PNG panel: intensity | static/dynamic segm (red = moving) | kmeans clusters | |scene flow| (JET)
// All VO_SF images are stored bottom-up (row 0 = bottom of the image), we flip back when drawing.
// flip_cols: true for the TUM driver (it feeds the solver images flipped in both axes, as datasets.cpp does).
struct SFStats { int valid; float mean_flow, max_flow, dyn_frac; };

inline SFStats sceneFlowPanel(VO_SF &cf, const std::string &png, bool flip_cols)
{
    const unsigned int rows = cf.rows, cols = cf.cols;
    const unsigned int lvl = round(log2(cf.width / cols));
    const Eigen::MatrixXf &dep = cf.depth_old[lvl];
    const Eigen::MatrixXf &inten = cf.intensity_old[lvl];
    cv::Mat I(rows, cols, CV_8UC3), S(rows, cols, CV_8UC3), K(rows, cols, CV_8UC3), M(rows, cols, CV_32FC1, cv::Scalar(0));
    SFStats st = {0, 0.f, 0.f, 0.f};
    double sum = 0.0, dyn = 0.0;
    for (unsigned int v = 0; v < rows; v++)
        for (unsigned int u = 0; u < cols; u++)
        {
            const unsigned int r = rows - 1 - v, c = flip_cols ? cols - 1 - u : u;
            const unsigned char g = (unsigned char)std::min(255.f, std::max(0.f, 255.f * inten(r, c)));
            I.at<cv::Vec3b>(v, u) = cv::Vec3b(g, g, g);
            S.at<cv::Vec3b>(v, u) = cv::Vec3b(255.f * cf.backg_image[2](r, c), 255.f * cf.backg_image[1](r, c), 255.f * cf.backg_image[0](r, c));
            K.at<cv::Vec3b>(v, u) = cv::Vec3b(255.f * cf.labels_image[2](r, c), 255.f * cf.labels_image[1](r, c), 255.f * cf.labels_image[0](r, c));
            if (dep(r, c) > 0.f)
            {
                const float m = std::sqrt(cf.motionfield[0](r, c) * cf.motionfield[0](r, c) + cf.motionfield[1](r, c) * cf.motionfield[1](r, c) + cf.motionfield[2](r, c) * cf.motionfield[2](r, c));
                M.at<float>(v, u) = m;
                sum += m; st.valid++;
                st.max_flow = std::max(st.max_flow, m);
                dyn += cf.backg_image[0](r, c);
            }
        }
    st.mean_flow = st.valid ? sum / st.valid : 0.f;
    st.dyn_frac = st.valid ? dyn / st.valid : 0.f;
    const float scale = st.max_flow > 0 ? 255.f / std::min(st.max_flow, 0.1f) : 1.f;   // saturate at 10 cm
    cv::Mat M8, Mc;
    M.convertTo(M8, CV_8UC1, scale);
    cv::applyColorMap(M8, Mc, cv::COLORMAP_JET);
    for (unsigned int v = 0; v < rows; v++)
        for (unsigned int u = 0; u < cols; u++)
            if (M.at<float>(v, u) == 0.f) Mc.at<cv::Vec3b>(v, u) = cv::Vec3b(0, 0, 0);
    cv::Mat top, bot, all;
    cv::hconcat(I, S, top); cv::hconcat(K, Mc, bot); cv::vconcat(top, bot, all);
    cv::putText(all, "intensity", cv::Point(5, 15), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 0), 1);
    cv::putText(all, "static(blue)/moving(red)", cv::Point(cols + 5, 15), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 0), 1);
    cv::putText(all, "geometric clusters", cv::Point(5, rows + 15), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 0), 1);
    cv::putText(all, "|scene flow| (0-10cm)", cv::Point(cols + 5, rows + 15), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 255, 255), 1);
    cv::imwrite(png, all);
    return st;
}
