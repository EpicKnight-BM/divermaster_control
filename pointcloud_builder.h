#ifndef POINTCLOUD_BUILDER_H
#define POINTCLOUD_BUILDER_H

#include <QImage>
#include <QMatrix4x4>
#include <QColor>
#include <QVector4D>
#include <vector>
#include <cstdint>
#include <cmath>

// Simple, dependency-free point container (no PCL required yet).
// Use imageToPointCloud to convert a dewarped sonar image (square, as produced by SonarView::dewarpImage)
// into a list of 3D points in meters. Coordinate convention:
//   - The dewarped image is treated as a top-down disk: pixel -> (xs, ys) in meters where
//       xs = (u - cx) / px_per_m
//       ys = -(v - cy) / px_per_m
//     i.e. image center = (0,0), +X to right, +Y forward (range), Z = 0 (sensor plane).
//   - Each generated point is transformed by the provided pose (QMatrix4x4) before being appended.
//
// Typical usage:
//   std::vector<PointCloudBuilder::Point> pts;
//   PointCloudBuilder::imageToPointCloud(img, px_per_m, poseMat, pts, 0.01f);
//
// Parameters:
//  - img            : ARGB32 dewarped image (alpha ignored). Brightness -> intensity.
//  - px_per_m       : pixels per meter used when dewarping (same as SonarView::m_px_per_m).
//  - pose           : 4x4 transform mapping sensor-local points to world coordinates.
//  - out            : destination vector to append points to.
//  - intensityThr   : ignore pixels with intensity below this (0..255). default 8.
//  - maxRangeM      : optional clamp for maximum range (meters). 0 means no clamp.
//  - decimateStride : sample every Nth pixel for speed (1 = every pixel).
//
namespace PointCloudBuilder {

struct Point {
    float x;
    float y;
    float z;
    float intensity;
    int frameId;  // Track which frame this point came from for aging/pruning
};

inline uint8_t pixelIntensity(const QImage &img, int u, int v) {
    // supports ARGB32 and Format_Grayscale8
    if (img.format() == QImage::Format_Grayscale8) {
        return static_cast<uint8_t>(img.constBits()[v * img.bytesPerLine() + u]);
    } else {
        QColor c = img.pixelColor(u, v);
        return static_cast<uint8_t>(qGray(c.rgb()));
    }
}

inline void imageToPointCloud(const QImage &img,
                              float px_per_m,
                              const QMatrix4x4 &pose,
                              std::vector<Point> &out,
                              uint8_t intensityThr = 8,
                              float maxRangeM = 0.0f,
                              int decimateStride = 1)
{
    if (img.isNull()) return;
    const int w = img.width();
    const int h = img.height();
    if (w <= 0 || h <= 0) return;
    if (decimateStride < 1) decimateStride = 1;

    // image center in pixels
    const float cx = float(w) * 0.5f;
    const float cy = float(h) * 0.5f;

    out.reserve(out.size() + (w/decimateStride)*(h/decimateStride)/4);

    for (int v = 0; v < h; v += decimateStride) {
        for (int u = 0; u < w; u += decimateStride) {
            // compute intensity / skip low values
            uint8_t inten = pixelIntensity(img, u, v);
            if (inten < intensityThr) continue;

            // map pixel to meters (same mapping used when precomputing dewarp maps)
            float xs = (float(u) - cx) / px_per_m;
            float ys = - (float(v) - cy) / px_per_m; // negative because image Y down to up in world

            // optional range clamp
            if (maxRangeM > 0.0f) {
                float r = std::sqrt(xs*xs + ys*ys);
                if (r > maxRangeM) continue;
            }

            Point p;
            // local coordinates: place on sensor plane Z=0
            QVector4D local(ys, xs, 0.0f, 1.0f);
            QVector4D world = pose * local;
            p.x = world.x();
            p.y = world.y();
            p.z = world.z();
            p.intensity = static_cast<float>(inten) / 255.0f;

            out.push_back(p);
        }
    }
}

} // namespace PointCloudBuilder

#endif // POINTCLOUD_BUILDER_H