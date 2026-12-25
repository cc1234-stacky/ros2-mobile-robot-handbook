#include "glviewport.h"

#include <QMouseEvent>
#include <QOpenGLContext>
#include <QWheelEvent>
#include <QtMath>
#include <vector>

namespace {

const char *kVertShader = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uMvp;
void main() {
    gl_Position = uMvp * vec4(aPos, 1.0);
}
)";

const char *kFragShader = R"(
#version 330 core
uniform vec3 uColor;
out vec4 FragColor;
void main() {
    FragColor = vec4(uColor, 1.0);
}
)";

// Unit cube centered at origin (12 triangles = 36 vertices).
const float kCubeVerts[] = {
    -0.5f,-0.5f,-0.5f,  0.5f,-0.5f,-0.5f,  0.5f, 0.5f,-0.5f,
     0.5f, 0.5f,-0.5f, -0.5f, 0.5f,-0.5f, -0.5f,-0.5f,-0.5f,
    -0.5f,-0.5f, 0.5f,  0.5f,-0.5f, 0.5f,  0.5f, 0.5f, 0.5f,
     0.5f, 0.5f, 0.5f, -0.5f, 0.5f, 0.5f, -0.5f,-0.5f, 0.5f,
    -0.5f, 0.5f, 0.5f, -0.5f, 0.5f,-0.5f, -0.5f,-0.5f,-0.5f,
    -0.5f,-0.5f,-0.5f, -0.5f,-0.5f, 0.5f, -0.5f, 0.5f, 0.5f,
     0.5f, 0.5f, 0.5f,  0.5f, 0.5f,-0.5f,  0.5f,-0.5f,-0.5f,
     0.5f,-0.5f,-0.5f,  0.5f,-0.5f, 0.5f,  0.5f, 0.5f, 0.5f,
    -0.5f,-0.5f,-0.5f,  0.5f,-0.5f,-0.5f,  0.5f,-0.5f, 0.5f,
     0.5f,-0.5f, 0.5f, -0.5f,-0.5f, 0.5f, -0.5f,-0.5f,-0.5f,
    -0.5f, 0.5f,-0.5f,  0.5f, 0.5f,-0.5f,  0.5f, 0.5f, 0.5f,
     0.5f, 0.5f, 0.5f, -0.5f, 0.5f, 0.5f, -0.5f, 0.5f,-0.5f,
};

} // namespace

GlViewport::GlViewport(QWidget *parent)
    : QOpenGLWidget(parent)
{
    setObjectName(QStringLiteral("glViewport"));
    setMinimumSize(320, 260);
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    setFormat(fmt);
}

GlViewport::~GlViewport()
{
    cleanupGL();
}

void GlViewport::cleanupGL()
{
    if (!glReady_ || !context() || !context()->isValid()) {
        glReady_ = false;
        return;
    }
    makeCurrent();
    if (cubeVbo_.isCreated())
        cubeVbo_.destroy();
    if (cubeVao_.isCreated())
        cubeVao_.destroy();
    if (gridVbo_.isCreated())
        gridVbo_.destroy();
    if (gridVao_.isCreated())
        gridVao_.destroy();
    shader_.removeAllShaders();
    glReady_ = false;
    doneCurrent();
}

void GlViewport::setTelemetry(double distanceM, int irMask)
{
    distanceM_ = distanceM;
    irMask_ = irMask & 0x0F;
    if (isVisible() && glReady_)
        update();
}

void GlViewport::initializeGL()
{
    if (!initializeOpenGLFunctions()) {
        glReady_ = false;
        return;
    }

    // Re-initialize cleanly if Qt recreates the OpenGL context (e.g. screen change/reparent).
    if (cubeVbo_.isCreated())
        cubeVbo_.destroy();
    if (cubeVao_.isCreated())
        cubeVao_.destroy();
    if (gridVbo_.isCreated())
        gridVbo_.destroy();
    if (gridVao_.isCreated())
        gridVao_.destroy();
    shader_.removeAllShaders();

    if (context()) {
        disconnect(context(), &QOpenGLContext::aboutToBeDestroyed, this, &GlViewport::cleanupGL);
        connect(context(), &QOpenGLContext::aboutToBeDestroyed, this, &GlViewport::cleanupGL,
                Qt::DirectConnection);
    }

    if (!shader_.addShaderFromSourceCode(QOpenGLShader::Vertex, kVertShader) ||
        !shader_.addShaderFromSourceCode(QOpenGLShader::Fragment, kFragShader) ||
        !shader_.link()) {
        shader_.removeAllShaders();
        glReady_ = false;
        return;
    }

    mvpLoc_ = shader_.uniformLocation("uMvp");
    colorLoc_ = shader_.uniformLocation("uColor");

    buildGeometry();
    resizeGL(width(), height());
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.08f, 0.11f, 0.16f, 1.0f);
    glReady_ = true;
}

void GlViewport::buildGeometry()
{
    cubeVao_.create();
    cubeVao_.bind();
    cubeVbo_.create();
    cubeVbo_.bind();
    cubeVbo_.allocate(kCubeVerts, sizeof(kCubeVerts));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
    cubeVbo_.release();
    cubeVao_.release();

    std::vector<float> grid;
    for (int i = -10; i <= 10; ++i) {
        const float p = i * 0.2f;
        grid.insert(grid.end(), {p, 0.0f, -2.0f, p, 0.0f, 2.0f});
        grid.insert(grid.end(), {-2.0f, 0.0f, p, 2.0f, 0.0f, p});
    }
    gridVertexCount_ = static_cast<int>(grid.size() / 3);

    gridVao_.create();
    gridVao_.bind();
    gridVbo_.create();
    gridVbo_.bind();
    gridVbo_.allocate(grid.data(), static_cast<int>(grid.size() * sizeof(float)));
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
    gridVbo_.release();
    gridVao_.release();
}

void GlViewport::resizeGL(int w, int h)
{
    proj_.setToIdentity();
    const float aspect = (h > 0) ? (static_cast<float>(w) / static_cast<float>(h)) : 1.0f;
    proj_.perspective(45.0f, aspect, 0.05f, 25.0f);
}

void GlViewport::drawBox(const QMatrix4x4 &vp, const QVector3D &center,
                         const QVector3D &scale, const QVector3D &color)
{
    QMatrix4x4 model;
    model.translate(center);
    model.scale(scale);
    shader_.setUniformValue(mvpLoc_, vp * model);
    shader_.setUniformValue(colorLoc_, color);
    glDrawArrays(GL_TRIANGLES, 0, 36);
}

void GlViewport::paintGL()
{
    if (!glReady_)
        return;

    glEnable(GL_DEPTH_TEST);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    const float yaw = qDegreesToRadians(yawDeg_);
    const float pitch = qDegreesToRadians(pitchDeg_);
    const QVector3D target(0.0f, 0.08f, -0.35f);
    const QVector3D eye = target + QVector3D(
        camDist_ * qCos(pitch) * qSin(yaw),
        camDist_ * qSin(pitch),
        camDist_ * qCos(pitch) * qCos(yaw));

    QMatrix4x4 view;
    view.lookAt(eye, target, QVector3D(0.0f, 1.0f, 0.0f));
    const QMatrix4x4 vp = proj_ * view;

    if (!shader_.bind())
        return;

    // Ground grid
    gridVao_.bind();
    shader_.setUniformValue(mvpLoc_, vp);
    shader_.setUniformValue(colorLoc_, QVector3D(0.24f, 0.30f, 0.38f));
    glDrawArrays(GL_LINES, 0, gridVertexCount_);
    gridVao_.release();

    // SmartCar chassis + wheels + 4 IR indicators + dynamic ultrasonic obstacle
    cubeVao_.bind();
    drawBox(vp, QVector3D(0.0f, 0.06f, 0.0f), QVector3D(0.18f, 0.06f, 0.22f), QVector3D(0.20f, 0.52f, 0.90f));
    drawBox(vp, QVector3D(-0.105f, 0.035f, 0.0f), QVector3D(0.03f, 0.07f, 0.08f), QVector3D(0.15f, 0.17f, 0.20f));
    drawBox(vp, QVector3D(0.105f, 0.035f, 0.0f), QVector3D(0.03f, 0.07f, 0.08f), QVector3D(0.15f, 0.17f, 0.20f));

    for (int i = 0; i < 4; ++i) {
        const bool active = ((irMask_ >> (3 - i)) & 1) != 0;
        const float x = -0.06f + i * 0.04f;
        const QVector3D col = active ? QVector3D(0.96f, 0.62f, 0.04f) : QVector3D(0.32f, 0.36f, 0.42f);
        drawBox(vp, QVector3D(x, 0.045f, -0.125f), QVector3D(0.025f, 0.025f, 0.02f), col);
    }

    if (distanceM_ >= 0.0) {
        const float d = static_cast<float>(qBound(0.05, distanceM_, 2.0));
        QVector3D obsCol(0.13f, 0.77f, 0.37f); // green (> 0.40 m)
        if (distanceM_ <= 0.18) {
            obsCol = QVector3D(0.94f, 0.27f, 0.27f); // red e-stop band
        } else if (distanceM_ <= 0.40) {
            obsCol = QVector3D(0.96f, 0.62f, 0.04f); // amber warning band
        }
        drawBox(vp, QVector3D(0.0f, 0.12f, -0.11f - d), QVector3D(0.32f, 0.24f, 0.04f), obsCol);
    }
    cubeVao_.release();
    shader_.release();
}

void GlViewport::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        dragging_ = true;
        lastMouse_ = event->position().toPoint();
        event->accept();
        return;
    }
    QOpenGLWidget::mousePressEvent(event);
}

void GlViewport::mouseMoveEvent(QMouseEvent *event)
{
    if (dragging_ && (event->buttons() & Qt::LeftButton)) {
        const QPoint cur = event->position().toPoint();
        const QPoint delta = cur - lastMouse_;
        lastMouse_ = cur;
        yawDeg_ -= delta.x() * 0.5f;
        pitchDeg_ = qBound(5.0f, pitchDeg_ + delta.y() * 0.4f, 80.0f);
        if (glReady_)
            update();
        event->accept();
        return;
    }
    QOpenGLWidget::mouseMoveEvent(event);
}

void GlViewport::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        dragging_ = false;
        event->accept();
        return;
    }
    QOpenGLWidget::mouseReleaseEvent(event);
}

void GlViewport::wheelEvent(QWheelEvent *event)
{
    camDist_ = qBound(0.6f, camDist_ - event->angleDelta().y() * 0.0015f, 6.0f);
    if (glReady_)
        update();
    event->accept();
}
