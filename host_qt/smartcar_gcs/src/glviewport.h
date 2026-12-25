#pragma once

#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPoint>

// Modern OpenGL 3.3 Core 3D telemetry viewport for SmartCar Ground Station.
// Renders ground grid, chassis, 4 IR indicator cubes, and live ultrasonic
// obstacle wall colored by safety band (<=0.18 m red, <=0.40 m amber, >0.40 m green).
class GlViewport : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT
public:
    explicit GlViewport(QWidget *parent = nullptr);
    ~GlViewport() override;

    void setTelemetry(double distanceM, int irMask);
    double lastDistanceM() const { return distanceM_; }
    int lastIrMask() const { return irMask_; }
    bool isGlReady() const { return glReady_; }

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    void cleanupGL();
    void buildGeometry();
    void drawBox(const QMatrix4x4 &vp, const QVector3D &center,
                 const QVector3D &scale, const QVector3D &color);

    bool glReady_ = false;
    QOpenGLShaderProgram shader_;
    QOpenGLVertexArrayObject cubeVao_;
    QOpenGLBuffer cubeVbo_{QOpenGLBuffer::VertexBuffer};
    QOpenGLVertexArrayObject gridVao_;
    QOpenGLBuffer gridVbo_{QOpenGLBuffer::VertexBuffer};
    int gridVertexCount_ = 0;

    int mvpLoc_ = -1;
    int colorLoc_ = -1;

    double distanceM_ = -1.0;
    int irMask_ = 0;
    float yawDeg_ = -35.0f;
    float pitchDeg_ = 26.0f;
    float camDist_ = 2.1f;
    bool dragging_ = false;
    QPoint lastMouse_;
    QMatrix4x4 proj_;
};
