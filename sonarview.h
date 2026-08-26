#ifndef SONARVIEW_H
#define SONARVIEW_H


#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLTexture>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLBuffer>
#include <QMatrix4x4>
#include <QQuaternion>
#include <QImage>
#include <vector>
#include <QFutureWatcher>
#include <QMutex>
#include <memory> // for std::shared_ptr

// OpenCV for dewarp/remap
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

// Point cloud helper (lightweight, header-only)
#include "pointcloud_builder.h"
#include "geometry_generator.h"

struct Pose {
    QMatrix4x4 mat; // 4x4 transform
};

// Shared data container to avoid duplicating heavy images/points in memory
struct SonarData {
    struct Frame {
        QOpenGLTexture *tex = nullptr; // Owned by the context that created it (tricky with sharing)
        // Actually, sharing QOpenGLTexture across contexts requires context sharing.
        // For simplicity and robustness without complex context management, we will keep the HEAVY QImages here
        // and let each view create its own lightweight texture wrappers if needed, OR we assume context sharing is enabled.
        //
        // BETTER APPROACH for this specific task:
        // Store the QImages (heavy) here.
        // Store the Point Cloud (heavy) here.
        // Each view will upload textures to GPU as needed (or we enable context sharing).
        
        QSize size;
        Pose pose;
        QImage origImg; // original grayscale image (Format_Grayscale8)
        QImage img;     // dewarped Grayscale8 suitable for texture / fallback
        bool dewarpPending = false;
        bool isDewarped = false;
    };

    std::vector<Frame> frames;
    std::vector<PointCloudBuilder::Point> accumulatedCloud;
    QMutex mutex; // Protects access to frames/cloud
};

class SonarView : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT
    
public:
    // Rendering modes
    enum RenderMode {
        POINTS,     // Legacy immediate mode points
        CUBES       // Instanced cubes
    };
    
public:
    explicit SonarView(QWidget *parent = nullptr);
    ~SonarView() override;

    // Set shared data source. If null, creates its own.
    void setSharedData(std::shared_ptr<SonarData> data);
    std::shared_ptr<SonarData> getSharedData() const { return m_data; }

    void clear();
    void loadSequence(const QStringList &imageFiles, const std::vector<Pose> &poses);
    void setFrame(int idx);
    int frameCount() const { return m_data ? m_data->frames.size() : 0; }
 
    // Dewarp control
    void setDewarpEnabled(bool enabled) { m_useDewarp = enabled; }
    void setDewarpParams(float fov_deg, float px_per_m) { m_fov_deg = fov_deg; m_px_per_m = px_per_m; m_dewarpInitialized = false; }
    bool dewarpEnabled() const { return m_useDewarp; }

    // Trigger dewarping for a specific frame if not already done
    void ensureFrameDewarped(int idx);
    
    // Prune dewarped images that are far from the current frame to save memory
    void pruneDewarpedFrames(int currentIdx);
 
    // Point cloud export / generation
    // Build a point cloud from the dewarped image at index 'idx'.
    // Returns true on success and fills 'out' with points (in world coordinates using the frame pose).
    bool buildPointCloudForFrame(int idx,
                                 std::vector<PointCloudBuilder::Point> &out,
                                 uint8_t intensityThr = 8,
                                 int decimateStride = 1,
                                 float maxRangeM = 0.0f);
 
    // Quick access to last generated cloud (may be empty)
    const std::vector<PointCloudBuilder::Point>& lastPointCloud() const { return m_pointCloud; }
 
    // Rendering / interaction controls for point cloud overlay
    void setShowPointCloud(bool show) { m_showPointCloud = show; update(); }
    bool showPointCloud() const { return m_showPointCloud; }
    void setPointCloudParams(uint8_t intensityThr, int decimateStride, float pointSize) {
        m_pointcloud_intensityThr = intensityThr;
        m_pointcloud_decimateStride = decimateStride;
        m_pointSize = pointSize;
    }
    
    // 3D object rendering controls
    void setRenderMode(RenderMode mode);
    RenderMode renderMode() const { return m_renderMode; }
    void setObjectScale(float scale) {
        if (std::abs(m_objectScale - scale) > 0.0001f) {
            m_objectScale = scale;
            clearAccumulatedCloud();
            update();
        }
    }
    float objectScale() const { return m_objectScale; }

    // Camera Mode
    enum CameraMode {
        ORBIT_OBJECT, // Third person: Camera orbits the center (IMU rotates position)
        LOOK_AROUND   // First person: Camera at origin, looking out (IMU rotates view)
    };
    void setCameraMode(CameraMode mode) { m_cameraMode = mode; update(); }
    CameraMode cameraMode() const { return m_cameraMode; }

    // View rotation control (IMU)
    void setViewRotation(const QQuaternion &q) { m_viewRotation = q; update(); }
    
    // Brightness threshold control (0-255)
    void setBrightnessThreshold(uint8_t threshold) {
        m_brightnessThreshold = threshold;
        m_pointcloud_intensityThr = threshold;
    }
    uint8_t brightnessThreshold() const { return m_brightnessThreshold; }
    
    // Frame history limit control
    void setFrameHistoryLimit(int frames) { m_frameHistoryLimit = frames; }
    int frameHistoryLimit() const { return m_frameHistoryLimit; }
    
    // Clear accumulated point cloud
    void clearAccumulatedCloud() {
        if (m_data) {
            QMutexLocker locker(&m_data->mutex);
            m_data->accumulatedCloud.clear();
            m_data->accumulatedCloud.shrink_to_fit();
        }
        m_pointCloud.clear();
        m_pointCloud.shrink_to_fit();
        update();
    }

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

private:
    std::shared_ptr<SonarData> m_data;
    
    // Local texture cache (maps frame index to GL texture for THIS context)
    // Since we can't easily share QOpenGLTexture objects across non-shared contexts without setup,
    // we'll create local textures from the shared QImages.
    // To save GPU memory, we could implement an LRU cache, but for now we'll just load them.
    // Wait, if we want to save RAM, we shouldn't duplicate textures on GPU either if possible.
    // But the user's complaint was likely about RAM (CPU memory) doubling because of the loaded QImages/Vectors.
    struct LocalTexture {
        QOpenGLTexture* tex = nullptr;
    };
    std::vector<LocalTexture> m_localTextures;

    int m_currentFrame = 0;
 
    // simple camera
    QMatrix4x4 m_projection;
    float m_cameraDistance = 5.0f;
    QQuaternion m_viewRotation;
    CameraMode m_cameraMode = ORBIT_OBJECT;
    
    // Optional explicit camera origin (used when setting camera from a pose)
    // If true, LOOK_AROUND will position the camera at m_cameraOrigin instead of the default distance.
    QVector3D m_cameraOrigin = QVector3D(0.0f, 0.0f, 0.0f);
    bool m_useExplicitCameraOrigin = false;

    void deleteTextures();
 
    // Dewarp / remap members (OpenCV)
    // Enable dewarp by default so users see dewarped output unless explicitly disabled.
    bool m_useDewarp = true;
    bool m_dewarpInitialized = false;
    float m_fov_deg = 120.0f;
    float m_px_per_m = 200.0f/3.0f;
    cv::Mat m_map_x; // CV_32FC1
    cv::Mat m_map_y; // CV_32FC1
    int m_dewarp_out_w = 0;
    int m_dewarp_out_h = 0;
    QMutex m_dewarpMutex;
 
    // Prepare remap (call once per source image size or when params change)
    void precomputeDewarpMaps(int src_w, int src_h);
 
    // Dewarp a single grayscale QImage (returns ARGB32 QImage suitable for texture)
    QImage dewarpImage(const QImage &src);
 
    // helper to convert cv::Mat (grayscale) to QImage Grayscale8
    static QImage matGrayToQImage(const cv::Mat &m);
 
    // background dewarp watchers (one per pending image)
    std::vector<QFutureWatcher<QImage>*> m_dewarpWatchers;

    // last generated point cloud (thread-affine; filled by buildPointCloudForFrame)
    std::vector<PointCloudBuilder::Point> m_pointCloud;
    // px_per_m used when mapping pixels -> meters (default matches SonarView)
    float m_pointcloud_px_per_m = 200.0f/3.0f;
 
    // Point cloud overlay configuration (runtime)
    bool m_showPointCloud = false;
    uint8_t m_pointcloud_intensityThr = 50;  // Updated default to match UI
    int m_pointcloud_decimateStride = 1;
    float m_pointSize = 2.0f; // GL point size in pixels
    
    // Point cloud accumulation and filtering
    // m_accumulatedCloud is now in m_data
    uint8_t m_brightnessThreshold = 80;  // Brightness threshold (0-255)
    int m_frameHistoryLimit = 50;  // Number of frames to keep in history
    
    // Modern OpenGL rendering (instanced 3D objects)
    RenderMode m_renderMode = POINTS;
    float m_objectScale = 0.05f;  // Size of each sphere/cube in meters
    // Optimization: avoid re-uploading instance buffer when data unchanged
    bool m_instanceBufferDirty = true;
    
    // Shader program (cube only)
    QOpenGLShaderProgram* m_cubeShader = nullptr;
    
    // Geometry buffers (cube)
    QOpenGLVertexArrayObject* m_cubeVAO = nullptr;
    QOpenGLBuffer* m_cubeVBO = nullptr;
    QOpenGLBuffer* m_cubeEBO = nullptr;
    int m_cubeIndexCount = 0;
    
    // Instance buffer (shared by sphere and cube)
    QOpenGLBuffer* m_instanceVBO = nullptr;
    
    // Helper methods for modern rendering
    QMatrix4x4 getCameraViewMatrix();
    void initializeShaders();
    void initializeGeometry();
    void cleanupModernGL();
    void updateInstanceBuffer();
    void renderInstanced();
};


#endif // SONARVIEW_H
