#include "sonarview.h"
#include <QFileInfo>
#include <QDebug>
#include <QPainter>
#include <QFuture>
#include <QtConcurrent/QtConcurrent>
#include <QMutexLocker>
#include <QDir>
#include <QCoreApplication>
#include <QDateTime>
#include <cmath>
#include <algorithm>
#include <unordered_set>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

// Helper for spatial hashing
static uint64_t hashPoint(float x, float y, float z, float voxelSize) {
    int64_t ix = static_cast<int64_t>(std::floor(x / voxelSize));
    int64_t iy = static_cast<int64_t>(std::floor(y / voxelSize));
    int64_t iz = static_cast<int64_t>(std::floor(z / voxelSize));
    
    // Simple hash combining 3 integers
    // Using primes to reduce collisions
    const uint64_t p1 = 73856093;
    const uint64_t p2 = 19349663;
    const uint64_t p3 = 83492791;
    
    return (static_cast<uint64_t>(ix) * p1) ^
           (static_cast<uint64_t>(iy) * p2) ^
           (static_cast<uint64_t>(iz) * p3);
}

SonarView::SonarView(QWidget *parent)
    : QOpenGLWidget(parent),
      m_cubeVAO(nullptr),
      m_cubeVBO(nullptr),
      m_cubeEBO(nullptr),
      m_instanceVBO(nullptr),
      m_cubeShader(nullptr) {
      
    // Initialize with empty data
    m_data = std::make_shared<SonarData>();
}

SonarView::~SonarView() {
    // Wait for any background dewarp tasks to finish and free watchers.
    for (auto w : m_dewarpWatchers) {
        if (w) {
            w->waitForFinished();
            delete w;
        }
    }
    m_dewarpWatchers.clear();

    makeCurrent();
    cleanupModernGL();
    deleteTextures();
    doneCurrent();
}

void SonarView::setSharedData(std::shared_ptr<SonarData> data) {
    if (data) {
        m_data = data;
        // Re-create local textures if needed, or just clear current ones
        makeCurrent();
        deleteTextures();
        doneCurrent();
        update();
    }
}

void SonarView::deleteTextures() {
    for (auto &lt : m_localTextures) {
        if (lt.tex) {
            delete lt.tex;
            lt.tex = nullptr;
        }
    }
    m_localTextures.clear();
}

void SonarView::clear() {
    makeCurrent();
    deleteTextures();
    doneCurrent();
    
    if (m_data) {
        QMutexLocker locker(&m_data->mutex);
        m_data->frames.clear();
        m_data->accumulatedCloud.clear();
    }
    update();
}

void SonarView::precomputeDewarpMaps(int src_w, int src_h) {
    // fast-path: compute desired output size first (cheap), then avoid recomputing maps
    const float PI = 3.14159265358979323846f;
    float m_per_px = 1.0f / m_px_per_m;
    float max_range_m = src_h * m_per_px;
    float diam_m = 2.0f * max_range_m;
    int diam_px = int(std::ceil(diam_m * m_px_per_m));
    if (diam_px <= 0) diam_px = std::max(src_w, src_h);
    int out_w = diam_px;
    int out_h = diam_px;

    // lock while checking/updating the shared maps to avoid races with background threads
    QMutexLocker locker(&m_dewarpMutex);
    if (m_dewarpInitialized && m_dewarp_out_w == out_w && m_dewarp_out_h == out_h) {
        // maps already valid for this configuration
        return;
    }

    m_map_x.create(out_h, out_w, CV_32FC1);
    m_map_y.create(out_h, out_w, CV_32FC1);

    float fov_rad = m_fov_deg * (PI / 180.0f);
    float half = fov_rad * 0.5f;

    for (int y = 0; y < out_h; ++y) {
        for (int x = 0; x < out_w; ++x) {
            float xs = (x - out_w/2.0f) / m_px_per_m;
            float ys = -(y - out_h/2.0f) / m_px_per_m;
            float r = std::sqrt(xs*xs + ys*ys);
            float theta = std::atan2(ys, xs);

            float src_x = (theta - (-half)) / fov_rad * (src_w - 1);
            float src_y = (r / max_range_m) * (src_h - 1);

            if (theta < -half || theta > half || r > max_range_m) {
                m_map_x.at<float>(y,x) = -1.0f;
                m_map_y.at<float>(y,x) = -1.0f;
            } else {
                m_map_x.at<float>(y,x) = src_x;
                m_map_y.at<float>(y,x) = src_y;
            }
        }
    }

    m_dewarp_out_w = out_w;
    m_dewarp_out_h = out_h;
    m_dewarpInitialized = true;
}

QImage SonarView::matGrayToQImage(const cv::Mat &m) {
    int w = m.cols;
    int h = m.rows;
    QImage img(w, h, QImage::Format_Grayscale8);
    for (int y = 0; y < h; ++y) {
        const uchar *row = m.ptr<uchar>(y);
        uchar *outRow = img.scanLine(y);
        memcpy(outRow, row, w);
    }
    return img;
}

QImage SonarView::dewarpImage(const QImage &src) {
    if (src.isNull()) return QImage();
    QImage gray = src.convertToFormat(QImage::Format_Grayscale8);
    int src_w = gray.width();
    int src_h = gray.height();

    // ensure maps match this source size (fast early-exit inside)
    precomputeDewarpMaps(src_w, src_h);

    // create cv::Mat referencing QImage buffer (no copy)
    cv::Mat srcMat(src_h, src_w, CV_8UC1, const_cast<uchar*>(gray.bits()), static_cast<size_t>(gray.bytesPerLine()));
    cv::Mat outMat;

    // perform remap (this is executed in background thread when called from loadSequence)
    cv::remap(srcMat, outMat, m_map_x, m_map_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));

    // convert resulting grayscale mat to Grayscale8 QImage for texture
    return matGrayToQImage(outMat);
}

void SonarView::loadSequence(const QStringList &imageFiles, const std::vector<Pose> &poses) {
    // If we are sharing data and the data is already populated, we don't need to reload everything!
    // However, to keep it simple and robust, we'll assume loadSequence is called on the MAIN view first,
    // which populates the data, and then the secondary view just sees it.
    // BUT, if we call loadSequence on both, we might double-load.
    //
    // Strategy: Check if data is already loaded with same size. If so, just rebuild local textures.
    // Actually, the caller (MainWindow) calls loadSequence on both.
    // We should probably only load into m_data if it's empty or if we are the "primary" loader.
    //
    // Better: MainWindow should call loadSequence on the primary view. The primary view populates m_data.
    // The secondary view, sharing m_data, just needs to be told "update your textures".
    //
    // Let's modify loadSequence to populate m_data. If m_data is shared, both see it.
    
    if (!m_data) return;

    makeCurrent();
    deleteTextures(); // Clear local GL textures
    
    // Only populate m_data if this is the primary view (or if we decide to overwrite)
    // For now, we'll assume that if we are calling loadSequence, we INTEND to replace the data.
    // NOTE: If both views share data, calling this twice (once per view) is wasteful but safe-ish
    // provided we lock. But ideally we only call it once.
    //
    // To avoid double loading, we can check if the data is already identical? No, hard to tell.
    // We will rely on MainWindow to call loadSequence ONLY on the main view, OR we accept the double work
    // if called twice.
    //
    // WAIT! If we share m_data, and View1 clears it and reloads, View2 sees the clear and reload.
    // So MainWindow should ONLY call loadSequence on ONE view.
    
    {
        QMutexLocker locker(&m_data->mutex);
        
        // If data is already populated (e.g. by the other view), we might just want to generate local textures.
        // But how do we know if it's "new" data or "same" data?
        // Let's assume for now that loadSequence implies "New Data".
        
        qDebug() << "Loading sequence. images:" << imageFiles.size() << "poses:" << poses.size();

        int n = std::min((int)imageFiles.size(), (int)poses.size());
        
        // We will rebuild m_data->frames
        m_data->frames.clear();
        m_data->frames.reserve(n);
        
        // Also clear local textures to match
        m_localTextures.resize(n);

        // clear previous watchers
        for (auto w : m_dewarpWatchers) {
            if (w) { w->waitForFinished(); delete w; }
        }
        m_dewarpWatchers.clear();
        m_dewarpWatchers.resize(n, nullptr);

        for (int i = 0; i < n; ++i) {
            QImage img(imageFiles.at(i));
            if (img.isNull()) {
                qWarning() << "Failed to load" << imageFiles.at(i);
                continue;
            }

            img = img.convertToFormat(QImage::Format_Grayscale8);

            // store original grayscale for background dewarp
            SonarData::Frame f;
            f.origImg = img;
            f.dewarpPending = false;

            // create a quick Grayscale8 image (already is, but ensure copy if needed)
            QImage quick = img.copy();
            
            // Create LOCAL texture for THIS context
            // QOpenGLTexture handles Grayscale8 by converting to Red or Luminance internally usually,
            // but to be safe and consistent with previous behavior (visuals), we might need to ensure format.
            // However, QOpenGLTexture(QImage) constructor handles formats automatically.
            QOpenGLTexture *tex = new QOpenGLTexture(quick);
            tex->setMinificationFilter(QOpenGLTexture::Linear);
            tex->setMagnificationFilter(QOpenGLTexture::Linear);
            m_localTextures[i].tex = tex;

            f.size = quick.size();
            f.pose = poses[i];
            f.img = quick; // initial image shown
            f.isDewarped = false;
            m_data->frames.push_back(f);
        }
        
        // Precompute maps once for the first image size to avoid lag on first frame
        if (!m_data->frames.empty() && m_useDewarp) {
            const QImage& first = m_data->frames[0].origImg;
            precomputeDewarpMaps(first.width(), first.height());
        }
    } // Release mutex before calling ensureFrameDewarped which might re-acquire it

    m_currentFrame = 0;
    
    // Trigger dewarp for the first few frames immediately
    if (m_useDewarp) {
        ensureFrameDewarped(0);
        // Prefetch a couple more
        // We need to be careful about accessing m_data->frames.size() without lock,
        // but since we just populated it and we are the main thread, it should be safe enough here
        // or we can just use the local 'n' variable if we kept it.
        // But ensureFrameDewarped handles locking internally.
        int count = 0;
        {
            QMutexLocker locker(&m_data->mutex);
            count = (int)m_data->frames.size();
        }
        
        for(int k=1; k<std::min(5, count); ++k) {
            ensureFrameDewarped(k);
        }
    }

    doneCurrent();
    update();
    qDebug() << "Loaded" << m_data->frames.size() << "frames into shared data";
}

void SonarView::pruneDewarpedFrames(int currentIdx) {
    if (!m_data) return;
    
    // Keep a window of frames around the current index
    // e.g. keep 50 frames before and 50 frames after
    const int KEEP_WINDOW = 50;
    
    QMutexLocker locker(&m_data->mutex);
    
    for (int i = 0; i < (int)m_data->frames.size(); ++i) {
        // Skip if it's within the window
        if (std::abs(i - currentIdx) <= KEEP_WINDOW) continue;
        
        SonarData::Frame &f = m_data->frames[i];
        
        // If it has a dewarped image, release it
        if (f.isDewarped && !f.img.isNull()) {
            // We revert f.img to a copy of origImg (or just clear it if we want to save more,
            // but SonarView expects f.img to be valid for display).
            // Actually, f.img is used for display. If we clear it, we can't display it if we jump there.
            // But if we jump there, setFrame -> ensureFrameDewarped will regenerate it.
            // So we can revert f.img to f.origImg (the raw polar image) which is small?
            // No, origImg is the same size (e.g. 1000x1000), just not dewarped.
            // Wait, origImg is the raw polar data. It might be smaller or same size.
            // The dewarped image is usually larger (e.g. 1000x1000 float map -> 1000x1000 image).
            // Actually, the main memory cost is holding thousands of 1MB images.
            
            // Revert to raw image to save space (assuming raw is what we want to fall back to, or just null?)
            // If we set it to null, paintGL might flicker or show black.
            // Let's revert to origImg (raw).
            f.img = f.origImg;
            f.isDewarped = false;
            f.dewarpPending = false; // Should be false anyway
            
            // Also, we should probably clear the local texture for this frame if it exists?
            // m_localTextures is in SonarView, not shared data.
            // We can't easily clear textures for ALL views from here.
            // But since we are in SonarView, we can clear OUR local texture.
            // However, pruneDewarpedFrames is called from setFrame, which runs on the main thread.
            // We can queue a texture cleanup?
            // For now, let's just free the CPU memory in m_data.
            // The GPU memory (textures) is handled by m_localTextures, which we should also prune?
        }
    }
    
    // Also prune local textures to avoid GPU memory leak
    // This must be done with context current, but setFrame is not guaranteed to have context.
    // We can't easily do it here.
    // But we can do it in paintGL or a separate cleanup method called from paintGL.
    // For now, let's rely on the fact that we reuse texture slots?
    // No, m_localTextures grows with frames.
    // We should implement texture pruning in paintGL.
}

void SonarView::ensureFrameDewarped(int idx) {
    if (!m_data || idx < 0 || idx >= (int)m_data->frames.size()) return;
    if (!m_useDewarp) return;

    // Check if already done or pending
    // We need a lock to check flags safely, but we shouldn't hold it while launching thread if possible
    // actually launching thread is fast.
    
    // Double-check locking pattern
    bool needsStart = false;
    QImage srcImg;
    
    {
        QMutexLocker locker(&m_data->mutex);
        SonarData::Frame &f = m_data->frames[idx];
        if (!f.isDewarped && !f.dewarpPending) {
            f.dewarpPending = true;
            srcImg = f.origImg;
            needsStart = true;
        }
    }
    
    if (needsStart && !srcImg.isNull()) {
        // Check if we already have a watcher for this index (should be null or finished)
        if (idx < m_dewarpWatchers.size()) {
            if (m_dewarpWatchers[idx]) {
                // Should not happen if logic is correct, but safety first
                if (m_dewarpWatchers[idx]->isRunning()) return;
                delete m_dewarpWatchers[idx];
                m_dewarpWatchers[idx] = nullptr;
            }
            
            QFuture<QImage> future = QtConcurrent::run([this, srcImg]() {
                return this->dewarpImage(srcImg);
            });
            
            QFutureWatcher<QImage> *watcher = new QFutureWatcher<QImage>(this);

            // Connect first so finished() can't be missed if the future completes quickly
            connect(watcher, &QFutureWatcher<QImage>::finished, this, [this, watcher, idx]() {
                QImage res = watcher->result();
                // apply result on GUI/GL thread
                if (m_data && idx >= 0 && idx < (int)m_data->frames.size()) {
                    QMutexLocker locker(&m_data->mutex);
                    SonarData::Frame &ff = m_data->frames[idx];
                    ff.img = res;
                    ff.dewarpPending = false;
                    ff.isDewarped = true;
    
                    // replace texture (must be done with GL context current)
                    // We only update texture if this frame is currently visible or close to visible?
                    // Actually, we should update it so it's ready.
                    // But we need to be careful about making context current from a slot that might be called anytime.
                    // Ideally we queue an update() and let paintGL handle texture upload.
                    // But paintGL checks m_localTextures vs m_data->frames.
                    
                    // Let's do the texture update here for immediate feedback, but safely.
                    // Note: makeCurrent() can fail if the widget is being destroyed.
                    if (isVisible()) {
                        makeCurrent();
                        if (idx < m_localTextures.size()) {
                            if (m_localTextures[idx].tex) { delete m_localTextures[idx].tex; m_localTextures[idx].tex = nullptr; }
                            if (!res.isNull()) {
                                m_localTextures[idx].tex = new QOpenGLTexture(res);
                                m_localTextures[idx].tex->setMinificationFilter(QOpenGLTexture::Linear);
                                m_localTextures[idx].tex->setMagnificationFilter(QOpenGLTexture::Linear);
                            }
                        }
                        doneCurrent();
                        update();
                    }
                }
                watcher->deleteLater();
                // IMPORTANT: We must clear the pointer in the vector so we don't double-delete or reuse
                if (idx < m_dewarpWatchers.size() && m_dewarpWatchers[idx] == watcher) {
                    m_dewarpWatchers[idx] = nullptr;
                }
            });

            // Register watcher and start future AFTER connecting to avoid race
            m_dewarpWatchers[idx] = watcher;
            watcher->setFuture(future);
        }
    }
}

void SonarView::setFrame(int idx) {
    if (!m_data) return;
    if (idx < 0) idx = 0;
    if (idx >= (int)m_data->frames.size()) idx = (int)m_data->frames.size() - 1;
    m_currentFrame = idx;

    // Trigger dewarp for this frame and next few (prefetch)
    if (m_useDewarp) {
        ensureFrameDewarped(idx);
        // Prefetch next 5 frames
        for (int k = 1; k <= 5; ++k) {
            if (idx + k < (int)m_data->frames.size()) {
                ensureFrameDewarped(idx + k);
            }
        }
        
        // Prune old dewarped images to save memory
        pruneDewarpedFrames(idx);
    }

    // Build and accumulate point cloud for the selected frame using current params
    if (m_showPointCloud) {
        // If frame isn't dewarped yet, we can't build point cloud accurately (or we build from raw?)
        // The buildPointCloudForFrame uses f.img. If f.img is raw, point cloud will be wrong.
        // We should wait? Or just skip?
        // For now, if it's not dewarped, f.img is the raw polar image.
        // PointCloudBuilder expects dewarped.
        // We can check isDewarped.
        
        bool ready = false;
        {
            QMutexLocker locker(&m_data->mutex);
            ready = m_data->frames[idx].isDewarped;
        }
        
        if (ready) {
            std::vector<PointCloudBuilder::Point> cloud;
            bool ok = buildPointCloudForFrame(m_currentFrame, cloud, m_brightnessThreshold, m_pointcloud_decimateStride, 0.0f);
            Q_UNUSED(ok);
        }
    }

    update();
}

bool SonarView::buildPointCloudForFrame(int idx,
                                        std::vector<PointCloudBuilder::Point> &out,
                                        uint8_t intensityThr,
                                        int decimateStride,
                                        float maxRangeM)
{
    out.clear();
    if (!m_data) return false;
    
    QMutexLocker locker(&m_data->mutex);
    
    if (idx < 0 || idx >= (int)m_data->frames.size()) return false;
    const SonarData::Frame &f = m_data->frames[idx];
    if (f.img.isNull()) return false;
 
    // 1. Prune old points FIRST so we don't check collisions against them
    if (!m_data->accumulatedCloud.empty()) {
        auto it = std::remove_if(m_data->accumulatedCloud.begin(), m_data->accumulatedCloud.end(),
            [idx, this](const PointCloudBuilder::Point &p) {
                return (idx - p.frameId) > m_frameHistoryLimit;
            });
        m_data->accumulatedCloud.erase(it, m_data->accumulatedCloud.end());
    }

    // 2. Build spatial index of EXISTING points
    // Use m_objectScale as voxel size to prevent overlap of rendered spheres/cubes
    float voxelSize = m_objectScale;
    if (voxelSize <= 0.001f) voxelSize = 0.02f; // safety minimum

    std::unordered_set<uint64_t> occupiedVoxels;
    occupiedVoxels.reserve(m_data->accumulatedCloud.size() * 2); // heuristic reserve

    for (const auto& p : m_data->accumulatedCloud) {
        occupiedVoxels.insert(hashPoint(p.x, p.y, p.z, voxelSize));
    }

    // 3. Generate NEW points from the current frame
    float pxpm = m_pointcloud_px_per_m > 0.0f ? m_pointcloud_px_per_m : m_px_per_m;
    std::vector<PointCloudBuilder::Point> rawPoints;
    PointCloudBuilder::imageToPointCloud(f.img, pxpm, f.pose.mat, rawPoints, intensityThr, maxRangeM, decimateStride);
 
    // 4. Sort new points by intensity (descending) so brightest get priority
    std::sort(rawPoints.begin(), rawPoints.end(), [](const PointCloudBuilder::Point& a, const PointCloudBuilder::Point& b) {
        return a.intensity > b.intensity;
    });

    // 5. Filter new points against the spatial index
    out.reserve(rawPoints.size());
    int addedCount = 0;
    
    for (auto &p : rawPoints) {
        uint64_t h = hashPoint(p.x, p.y, p.z, voxelSize);
        if (occupiedVoxels.find(h) == occupiedVoxels.end()) {
            // Voxel is free!
            p.frameId = idx;
            out.push_back(p);
            occupiedVoxels.insert(h); // Mark as occupied for subsequent points in this frame
            addedCount++;
        }
    }

    // Cap the number of points per frame if needed (though spatial filter usually handles this naturally)
    const size_t MAX_POINTS_PER_FRAME = 20000;
    if (out.size() > MAX_POINTS_PER_FRAME) {
        out.resize(MAX_POINTS_PER_FRAME);
    }
    
    // 6. Add accepted points to accumulated cloud
    m_data->accumulatedCloud.insert(m_data->accumulatedCloud.end(), out.begin(), out.end());
    
    {
        static qint64 lastLogMs = 0;
        qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
        if (nowMs - lastLogMs >= 1000) { // throttle to once per second
            qDebug() << "SonarView::buildPointCloudForFrame - frame" << idx
                     << "raw=" << rawPoints.size()
                     << "accepted=" << addedCount
                     << "total=" << m_data->accumulatedCloud.size();
            lastLogMs = nowMs;
        }
    }
    
    // Copy accumulated cloud to rendering buffer
    m_pointCloud = m_data->accumulatedCloud;
    // Mark instance buffer dirty so GPU upload occurs on next render
    m_instanceBufferDirty = true;
    
    return true;
}

void SonarView::initializeGL() {
    initializeOpenGLFunctions();
    
    // Check OpenGL version
    qDebug() << "OpenGL Version:" << (const char*)glGetString(GL_VERSION);
    qDebug() << "GLSL Version:" << (const char*)glGetString(GL_SHADING_LANGUAGE_VERSION);
    
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // enable depth testing so objects are occluded correctly
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glClearDepth(1.0f);

    // helpful defaults for fixed-function textured rendering
    glEnable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);
    
    // Initialize modern OpenGL components
    initializeShaders();
    initializeGeometry();

    qDebug() << "SonarView::initializeGL widget size" << width() << "x" << height();
}

void SonarView::resizeGL(int w, int h) {
    // update GL viewport (account for device pixel ratio)
    int dp = this->devicePixelRatio();
    glViewport(0, 0, w * dp, h * dp);
    qDebug() << "SonarView::resizeGL" << w << "x" << h << "devicePixelRatio=" << dp;

    m_projection.setToIdentity();
    float aspect = float(w) / float(h ? h : 1);
    m_projection.perspective(45.0f, aspect, 0.01f, 100.0f);
}

void SonarView::paintGL() {
        // Bright background while debugging so the GL area is obvious
        glClearColor(0.0f, 0.0f, 0.0f, 1.0f); // magenta
    
        // Ensure depth testing is enabled every frame: QOpenGLWidget may reset GL state
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
    
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    static int paintCtr = 0;
    if (++paintCtr % 60 == 0) { // Log roughly once per second at 60fps
        qDebug() << "SonarView::paintGL widget size" << width() << "x" << height()
                 << "frames" << (m_data ? m_data->frames.size() : 0) << "currentFrame" << m_currentFrame
                 << "showPointCloud=" << m_showPointCloud;
    }

    if (!m_data || m_data->frames.empty()) return;

    // Ensure local textures exist for current frame (lazy load if needed, though loadSequence does it)
    // If we are the secondary view and loadSequence wasn't called on us, we need to create textures from m_data
    if (m_localTextures.size() != m_data->frames.size()) {
        m_localTextures.resize(m_data->frames.size());
    }
    
    // Prune distant textures to save GPU memory
    const int TEXTURE_KEEP_WINDOW = 50;
    for (size_t i = 0; i < m_localTextures.size(); ++i) {
        // If far from current frame, delete texture
        if (std::abs((int)i - m_currentFrame) > TEXTURE_KEEP_WINDOW) {
            if (m_localTextures[i].tex) {
                delete m_localTextures[i].tex;
                m_localTextures[i].tex = nullptr;
            }
        } else {
            // If close to current frame, ensure texture exists
            if (!m_localTextures[i].tex && i < m_data->frames.size() && !m_data->frames[i].img.isNull()) {
                 m_localTextures[i].tex = new QOpenGLTexture(m_data->frames[i].img);
                 m_localTextures[i].tex->setMinificationFilter(QOpenGLTexture::Linear);
                 m_localTextures[i].tex->setMagnificationFilter(QOpenGLTexture::Linear);
            }
        }
    }

    // Get camera view matrix (Orbit behavior)
    QMatrix4x4 view = getCameraViewMatrix();

    if (m_showPointCloud) {
        // Choose rendering method based on mode
        if (m_renderMode == POINTS) {
            // Legacy immediate mode rendering
            glDisable(GL_TEXTURE_2D);
            glPointSize(std::max(1.0f, m_pointSize));
            QMatrix4x4 projView = m_projection * view;

            // Use projection matrix to transform world to clip (simple fixed-function path)
            glMatrixMode(GL_PROJECTION);
            glPushMatrix();
            glLoadMatrixf(projView.constData());
            glMatrixMode(GL_MODELVIEW);
            glPushMatrix();
            glLoadIdentity();

            // draw at most MAX_DRAW_POINTS to avoid overwhelming the GL driver
            const size_t MAX_DRAW_POINTS = 20000;
            size_t drawCount = std::min(m_pointCloud.size(), MAX_DRAW_POINTS);
            glBegin(GL_POINTS);
            for (size_t i = 0; i < drawCount; ++i) {
                const auto &p = m_pointCloud[i];
                // Color from stored intensity
                glColor3f(p.intensity, p.intensity, p.intensity);
                glVertex3f(p.x, p.y, p.z);
            }
            glEnd();

            glPopMatrix();
            glMatrixMode(GL_PROJECTION);
            glPopMatrix();
            glMatrixMode(GL_MODELVIEW);

            // restore color to white
            glColor3f(1,1,1);
        } else {
            // Modern instanced rendering (spheres or cubes)
            glDisable(GL_TEXTURE_2D);
            renderInstanced();
        }
    } else {
        // draw all frames as textured quads placed using their pose
        for (size_t i = 0; i < m_data->frames.size(); ++i) {
            const SonarData::Frame &f = m_data->frames[i];
            
            // Use local texture
            if (i >= m_localTextures.size() || !m_localTextures[i].tex) continue;
            QOpenGLTexture* tex = m_localTextures[i].tex;

            // Use pose matrix (assume pose.mat maps sonar local coordinates to world)
            QMatrix4x4 model = f.pose.mat;

            // scale the quad so that image covers a unit area based on aspect
            float w = float(f.size.width());
            float h = float(f.size.height());
            float aspect = w / (h > 0 ? h : 1.0f);
            // We treat the image quad in X (horizontal) = [-0.5,0.5], Y (range) = [0,1]
            QMatrix4x4 quadScale;
            quadScale.scale(1.0f * aspect, 1.0f, 1.0f);

            QMatrix4x4 mvp = m_projection * view * model * quadScale;

            // Because this is a simple example without shaders, we'll use immediate GL to draw textured quad
            tex->bind();
            glMatrixMode(GL_PROJECTION);
            glPushMatrix();
            glLoadMatrixf(mvp.constData());

            glMatrixMode(GL_MODELVIEW);
            glPushMatrix();
            glLoadIdentity();

            glEnable(GL_TEXTURE_2D);
            glBegin(GL_QUADS);
            // quad in local sonar coordinates: x left-right, y range (we map rows->angle but here using full image)
            glTexCoord2f(0.0f, 0.0f); glVertex3f(-0.5f, 0.0f, 0.0f);
            glTexCoord2f(1.0f, 0.0f); glVertex3f( 0.5f, 0.0f, 0.0f);
            glTexCoord2f(1.0f, 1.0f); glVertex3f( 0.5f, 1.0f, 0.0f);
            glTexCoord2f(0.0f, 1.0f); glVertex3f(-0.5f, 1.0f, 0.0f);
            glEnd();
            glDisable(GL_TEXTURE_2D);

            glPopMatrix();
            glMatrixMode(GL_PROJECTION);
            glPopMatrix();
            glMatrixMode(GL_MODELVIEW);

            tex->release();

            // optionally highlight current frame
            if ((int)i == m_currentFrame) {
                // draw a simple wireframe quad in world space
                QMatrix4x4 mvp2 = m_projection * view * model * quadScale;
                glMatrixMode(GL_PROJECTION);
                glPushMatrix();
                glLoadMatrixf(mvp2.constData());
                glMatrixMode(GL_MODELVIEW);
                glPushMatrix();
                glLoadIdentity();
                glColor3f(1.0f, 0.7f, 0.2f);
                glBegin(GL_LINE_LOOP);
                glVertex3f(-0.5f, 0.0f, 0.0f);
                glVertex3f( 0.5f, 0.0f, 0.0f);
                glVertex3f( 0.5f, 1.0f, 0.0f);
                glVertex3f(-0.5f, 1.0f, 0.0f);
                glEnd();
                glPopMatrix();
                glMatrixMode(GL_PROJECTION);
                glPopMatrix();
                glMatrixMode(GL_MODELVIEW);
                glColor3f(1,1,1);
            }

            // Only draw a limited number of frames for speed (e.g. last 200)
            if (m_data->frames.size() > 200 && i > 200) break;
        }
    }

    // QPainter fallback: draw the current dewarped image when not rendering the point cloud.
    // This preserves the previous appearance for the dewarped video while keeping the
    // point-cloud rendering path unobstructed.
    if (!m_data->frames.empty()) {
        // When the point-cloud overlay is off, draw the current frame via QPainter
        // as before (this gives the same 2D dewarped look the UI used to show).
        if (!m_showPointCloud) {
            const SonarData::Frame &cur = m_data->frames[m_currentFrame];
            if (!cur.img.isNull()) {
                QPainter p(this);
                p.drawImage(rect(), cur.img);
            }
        }
    } else {
        // Nothing loaded -> simple placeholder
        QPainter p(this);
        p.fillRect(rect(), Qt::black);
    }

    // Overlay: show yaw / pitch (degrees) and normalized view direction when in LOOK_AROUND mode
    if (m_cameraMode == LOOK_AROUND) {
        // Compute forward vector from current view rotation
        QVector3D forwardDefault(0, 0, -1);
        QVector3D forward = m_viewRotation.rotatedVector(forwardDefault);
        QVector3D dir = forward.normalized();

        // Compute yaw and pitch in radians
        // Yaw: rotation around Y axis (heading). atan2(x, z) gives angle relative to +Z.
        // Pitch: rotation around X axis (positive = look down). Use atan2(-y, sqrt(x^2+z^2)) for conventional sign.
        const double RAD2DEG = 180.0 / 3.14159265358979323846;
        double yawRad = std::atan2(dir.x(), dir.z());
        double pitchRad = std::atan2(-dir.y(), std::sqrt(dir.x()*dir.x() + dir.z()*dir.z()));
        double yawDeg = yawRad * RAD2DEG;
        double pitchDeg = pitchRad * RAD2DEG;

        // Format text
        QString txt;
        txt += QString("Yaw: %1°\n").arg(QString::number(yawDeg, 'f', 1));
        txt += QString("Pitch: %1°\n").arg(QString::number(pitchDeg, 'f', 1));
        txt += QString("Dir: (%1, %2, %3)").arg(QString::number(dir.x(), 'f', 3),
                                              QString::number(dir.y(), 'f', 3),
                                              QString::number(dir.z(), 'f', 3));

        // Draw overlay using QPainter (on top of GL content)
        QPainter overlay(this);
        overlay.setPen(QPen(Qt::yellow));
        QFont f = overlay.font();
        f.setPointSize(10);
        overlay.setFont(f);
        QRect rc(10, 10, 320, 80);
        overlay.drawText(rc, Qt::AlignLeft | Qt::AlignTop, txt);
    }
}


// ============================================================================
// Modern OpenGL Rendering Implementation
// ============================================================================

QMatrix4x4 SonarView::getCameraViewMatrix() {
    QMatrix4x4 view;
    
    if (m_cameraMode == ORBIT_OBJECT) {
        // Orbit camera: Rotate the camera position around the target (0,0,0)
        // Start with camera at a distance along Z axis
        QVector3D eyeDefault(0, 0, m_cameraDistance);
        QVector3D upDefault(0, 1, 0);
        
        // Apply the view rotation to the camera position and up vector
        // This makes the camera orbit around the center
        QVector3D eye = m_viewRotation.rotatedVector(eyeDefault);
        QVector3D up = m_viewRotation.rotatedVector(upDefault);
        QVector3D center(0, 0, 0);
        
        view.lookAt(eye, center, up);
    } else {
        // Look Around camera: Camera stays at origin (or fixed distance), looking OUT
        // This is the "First Person" style view where IMU rotates the view direction
        
        // We want to look FROM (0,0,dist) TOWARDS rotated direction?
        // Or FROM (0,0,0) TOWARDS rotated direction?
        // If we are at (0,0,0), we can't see the origin.
        // Usually "Look Around" means we are at center and look out.
        // But our objects are centered at (0,0,0).
        // So we probably want to be at (0,0,dist) and rotate the CAMERA itself.
        
        // Standard FPS camera:
        // View = Rotation * Translation
        // We want to rotate the world opposite to camera rotation.
        // view.rotate(m_viewRotation.conjugated()); // Rotate world by inverse of camera rot
        // view.translate(0, 0, -m_cameraDistance);  // Move world away
        
        // Let's try standard lookAt logic for this too to be consistent:
        // Eye is fixed at (0,0,dist)
        // Center is Eye + ForwardVector
        // ForwardVector is rotated by m_viewRotation
        
        QVector3D eye(0, 0, m_cameraDistance);
        QVector3D forwardDefault(0, 0, -1); // Looking into screen
        QVector3D upDefault(0, 1, 0);
        
        QVector3D forward = m_viewRotation.rotatedVector(forwardDefault);
        QVector3D up = m_viewRotation.rotatedVector(upDefault);
        QVector3D center = eye + forward;
        
        view.lookAt(eye, center, up);
    }
    
    return view;
}

void SonarView::initializeShaders() {
    qDebug() << "SonarView::initializeShaders - Initializing shaders";
    qDebug() << "Current working directory:" << QDir::currentPath();
    
    // Helper lambda to find shader file in multiple locations
    auto findShaderFile = [](const QString& filename) -> QString {
        QStringList searchPaths = {
            filename,                                    // Current directory
            "../" + filename,                            // One level up (common for build dirs)
            "../../" + filename,                         // Two levels up
            "../../../" + filename,                      // Three levels up
            QCoreApplication::applicationDirPath() + "/" + filename,  // Next to executable
            QCoreApplication::applicationDirPath() + "/../" + filename,  // One up from exe
            QCoreApplication::applicationDirPath() + "/../../" + filename,  // Two up from exe
            QCoreApplication::applicationDirPath() + "/../../../" + filename  // Three up from exe
        };
        
        for (const QString& path : searchPaths) {
            QFileInfo fileInfo(path);
            if (fileInfo.exists() && fileInfo.isFile()) {
                qDebug() << "Found shader at:" << fileInfo.absoluteFilePath();
                return fileInfo.absoluteFilePath();
            }
        }
        
        qWarning() << "Shader file not found:" << filename;
        qWarning() << "Searched in:" << searchPaths;
        return QString();
    };
    
    // Load cube shaders
    QString cubeVertPath = findShaderFile("shaders/cube.vert");
    QString cubeFragPath = findShaderFile("shaders/cube.frag");
    
    bool cubeSuccess = false;
    if (!cubeVertPath.isEmpty() && !cubeFragPath.isEmpty()) {
        m_cubeShader = new QOpenGLShaderProgram(this);
        
        if (!m_cubeShader->addShaderFromSourceFile(QOpenGLShader::Vertex, cubeVertPath)) {
            qWarning() << "Failed to compile cube vertex shader:" << m_cubeShader->log();
        } else if (!m_cubeShader->addShaderFromSourceFile(QOpenGLShader::Fragment, cubeFragPath)) {
            qWarning() << "Failed to compile cube fragment shader:" << m_cubeShader->log();
        } else if (!m_cubeShader->link()) {
            qWarning() << "Failed to link cube shader program:" << m_cubeShader->log();
        } else {
            qDebug() << "Cube shader program linked successfully";
            cubeSuccess = true;
        }
        
        if (!cubeSuccess) {
            delete m_cubeShader;
            m_cubeShader = nullptr;
        }
    }
    
    // Warn if cube shader failed to load
    if (!cubeSuccess) {
        qWarning() << "========================================";
        qWarning() << "WARNING: Cube shader failed to load!";
        qWarning() << "3D rendering will fall back to POINTS mode.";
        qWarning() << "========================================";
    }
}

void SonarView::initializeGeometry() {
    qDebug() << "SonarView::initializeGeometry - Creating geometry buffers";
    
    // ========== Cube Geometry ==========
    GeometryGenerator::Mesh cubeMesh = GeometryGenerator::generateCube();
    m_cubeIndexCount = cubeMesh.indexCount;
    
    m_cubeVAO = new QOpenGLVertexArrayObject(this);
    m_cubeVAO->create();
    m_cubeVAO->bind();
    
    // Create and fill vertex buffer
    m_cubeVBO = new QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
    m_cubeVBO->create();
    m_cubeVBO->bind();
    m_cubeVBO->allocate(cubeMesh.vertices.data(), cubeMesh.vertices.size() * sizeof(float));
    
    // Set up vertex attributes (position and normal)
    // Position (location = 0)
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    
    // Normal (location = 1)
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    
    // Create and fill index buffer
    m_cubeEBO = new QOpenGLBuffer(QOpenGLBuffer::IndexBuffer);
    m_cubeEBO->create();
    m_cubeEBO->bind();
    m_cubeEBO->allocate(cubeMesh.indices.data(), cubeMesh.indices.size() * sizeof(unsigned int));
    
    m_cubeVAO->release();
    
    qDebug() << "Cube geometry created: vertices=" << cubeMesh.vertexCount
             << "indices=" << cubeMesh.indexCount;
    
    // ========== Instance Buffer (shared) ==========
    m_instanceVBO = new QOpenGLBuffer(QOpenGLBuffer::VertexBuffer);
    m_instanceVBO->create();
    
    qDebug() << "Instance buffer created";
}

void SonarView::cleanupModernGL() {
    // Clean up shaders
    delete m_cubeShader;
    m_cubeShader = nullptr;
    
    // Clean up cube geometry
    delete m_cubeVAO;
    m_cubeVAO = nullptr;
    delete m_cubeVBO;
    m_cubeVBO = nullptr;
    delete m_cubeEBO;
    m_cubeEBO = nullptr;
    
    // Clean up instance buffer
    delete m_instanceVBO;
    m_instanceVBO = nullptr;
}

void SonarView::updateInstanceBuffer() {
    if (!m_instanceVBO || m_pointCloud.empty()) return;
    
    // Prepare instance data (position + intensity for each point)
    std::vector<float> instanceData;
    instanceData.reserve(m_pointCloud.size() * 4);  // 3 for position + 1 for intensity
    
    for (const auto& point : m_pointCloud) {
        // Position
        instanceData.push_back(point.x);
        instanceData.push_back(point.y);
        instanceData.push_back(point.z);
        
        // Intensity
        instanceData.push_back(point.intensity);
    }
    
    // Upload to GPU
    m_instanceVBO->bind();
    m_instanceVBO->allocate(instanceData.data(), instanceData.size() * sizeof(float));
    m_instanceVBO->release();
}

void SonarView::renderInstanced() {
    if (m_pointCloud.empty()) return;
    
    // Update instance buffer with current point cloud only when data changed
    if (m_instanceBufferDirty) {
        updateInstanceBuffer();
        m_instanceBufferDirty = false;
    }
    
    // Select shader and geometry based on render mode
    QOpenGLShaderProgram* shader = nullptr;
    QOpenGLVertexArrayObject* vao = nullptr;
    int indexCount = 0;
    
    if (m_renderMode == CUBES) {
        shader = m_cubeShader;
        vao = m_cubeVAO;
        indexCount = m_cubeIndexCount;
    } else {
        return;  // Invalid mode
    }
    
    if (!shader || !vao || !m_instanceVBO) {
        qWarning() << "Shader or geometry not initialized for instanced rendering - falling back to POINTS mode";
        qWarning() << "shader=" << (shader ? "valid" : "NULL")
                   << "vao=" << (vao ? "valid" : "NULL")
                   << "instanceVBO=" << (m_instanceVBO ? "valid" : "NULL");
        // Fall back to POINTS mode
        m_renderMode = POINTS;
        return;
    }
    
    // Check if shader is properly linked
    if (!shader->isLinked()) {
        qWarning() << "Shader program is not linked - falling back to POINTS mode";
        m_renderMode = POINTS;
        return;
    }
    
    // Bind shader program
    shader->bind();
    
    // Set up camera matrices
    QMatrix4x4 view = getCameraViewMatrix();

    shader->setUniformValue("projection", m_projection);
    shader->setUniformValue("view", view);
    shader->setUniformValue("objectScale", m_objectScale);
    
    // Bind VAO
    vao->bind();
    
    // Defensive: ensure per-instance attributes are enabled and divisors set in case VAO state was lost.
    // Bind the instance buffer and set per-instance attribute pointers for this draw.
    // (Doing this per-frame avoids subtle VAO-binding issues across contexts/drivers.)
    m_instanceVBO->bind();
    const int INSTANCE_STRIDE = 4 * sizeof(float);
    
    // Instance position -> location 2
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, INSTANCE_STRIDE, (void*)0);
    glVertexAttribDivisor(2, 1);
    
    // Instance intensity -> location 3
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, INSTANCE_STRIDE, (void*)(3 * sizeof(float)));
    glVertexAttribDivisor(3, 1);
    
    // Draw instanced geometry
    int instanceCount = static_cast<int>(m_pointCloud.size());
    glDrawElementsInstanced(GL_TRIANGLES, indexCount, GL_UNSIGNED_INT, 0, instanceCount);
    
    // Disable per-instance attributes after draw (restore to safe state)
    glVertexAttribDivisor(2, 0);
    glVertexAttribDivisor(3, 0);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    
    vao->release();
    m_instanceVBO->release();
    shader->release();
    
    static int renderCtr = 0;
    if (++renderCtr % 60 == 0) {
        qDebug() << "Rendered" << instanceCount << "instances with mode" << m_renderMode;
    }
}

void SonarView::setRenderMode(RenderMode mode) {
    if (m_renderMode != mode) {
        m_renderMode = mode;
        qDebug() << "Render mode changed to" << mode;
        update();
    }
}
