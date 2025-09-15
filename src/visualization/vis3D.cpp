#include "vis3D.h"
#include <Magnum/MeshTools/Compile.h>
#include <Magnum/Primitives/UVSphere.h>

using namespace Magnum;

OrbitalApp::OrbitalApp(const Arguments& arguments)
    : Platform::Sdl2Application{arguments, Configuration{}.setTitle("Orbit Simulator")} {

    // Create sphere mesh
    sphereMesh = MeshTools::compile(Primitives::uvSphereSolid(32, 32));

    // Initialize Phong shader
    shader = Shaders::Phong{};

    // Set up camera projection
    camera.setProjectionMatrix(Matrix4::perspectiveProjection(
        35.0_degf, Vector2{windowSize()}.aspectRatio(), 0.01f, 1000.0f))
        .setTransformation(Matrix4::lookAt(camPos, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}));

    setSwapInterval(SwapInterval::NoSync);
    setMinimalLoopPeriod(16);  // ~60 FPS
}

void OrbitalApp::drawEvent() {
    GL::defaultFramebuffer.clear(GL::FramebufferClear::Color | GL::FramebufferClear::Depth);

    // Example: draw a sphere at origin
    drawSphere({0.0f, 0.0f, 0.0f}, 1.0f);

    swapBuffers();
    redraw();
}

void OrbitalApp::drawSphere(const Vector3& position, float radius) {
    Matrix4 transformation = Matrix4::translation(position) * Matrix4::scaling(Vector3{radius});

    shader
        .setLightPosition({10.0f, 10.0f, 10.0f})
        .setDiffuseColor(0x6699ff_rgbf)
        .setTransformationMatrix(transformation)
        .setProjectionMatrix(camera.projectionMatrix())
        .setNormalMatrix(transformation.normalMatrix());

    sphereMesh.draw(shader);
}

void OrbitalApp::viewportEvent(ViewportEvent& event) {
    GL::defaultFramebuffer.setViewport({{}, event.framebufferSize()});
    camera.setProjectionMatrix(Matrix4::perspectiveProjection(
        35.0_degf, Vector2{event.windowSize()}.aspectRatio(), 0.01f, 1000.0f));
}

void OrbitalApp::tickEvent() {
    // Update physics or orbital system here
    redraw();
}

void OrbitalApp::keyPressEvent(KeyEvent& event) {
    if (event.key() == KeyEvent::Key::Esc)
        exit();
}

void OrbitalApp::mouseScrollEvent(MouseScrollEvent& event) {
    zoomLevel += event.offset().y();
    camZoom *= std::pow(zoomBase, zoomLevel);
    camPos = {0.0f, 0.0f, float(camZoom)};
    camera.setTransformation(Matrix4::lookAt(camPos, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}));
}