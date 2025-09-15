#include "visualize.h"

void drawCircle(float radius, int segments) {
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(0.0f, 0.0f); // Center
    for (int i = 0; i <= segments; ++i) {
        float angle = 2.0f * M_PI * i / segments;
        glVertex2f(cos(angle) * radius, sin(angle) * radius);
    }
    glEnd();
}


// Globals for camera
static double camX = 0.0;
static double camY = 0.0;
static double zoomLevel = 0.0;
const double zoomBase = 1.1;
static double camZoom = 100.0;  // initial zoom: 1 AU = 100 pixels

// Scroll callback for zoom
void scroll_callback(GLFWwindow* window, double xoffset, double yoffset) {
    zoomLevel += yoffset;
    if (zoomLevel < -100) zoomLevel = -100;
    if (zoomLevel > 100) zoomLevel = 100;
    camZoom = pow(zoomBase, zoomLevel) * 100.0; // scale base zoom by 100 pixels/AU
    std::cout << "Zoom level: " << zoomLevel << ", Zoom factor (pixels/AU): " << camZoom << std::endl;
}

// Keyboard input for panning camera
void process_input(GLFWwindow* window) {
    const double panSpeed = 0.01 / camZoom; // pan speed scales inversely with zoom for consistent feel

    if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)  camX -= panSpeed;
    if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS) camX += panSpeed;
    if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)    camY += panSpeed;
    if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)  camY -= panSpeed;
}

int draw2D(OrbitalSystem& obj) {
    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return -1;
    }

    GLFWwindow* window = glfwCreateWindow(800, 600, "Planetary Scale Simulation (Normalized)", NULL, NULL);
    if (!window) {
        std::cerr << "Failed to create GLFW window\n";
        glfwTerminate();
        return -1;
    }

    glfwMakeContextCurrent(window);
    glfwSetScrollCallback(window, scroll_callback);

    int w, h;
    glfwGetFramebufferSize(window, &w, &h);

    const double fixed_dt = 1.0 / 60.0;
    double lastTime = glfwGetTime();
    double accumulator = 0.0;

    while (!glfwWindowShouldClose(window)) {
        double currentTime = glfwGetTime();
        double frameTime = currentTime - lastTime;
        lastTime = currentTime;

        accumulator += frameTime;

        // Run physics in fixed steps as many times as needed to catch up
        while (accumulator >= fixed_dt) {
            step(obj);
            accumulator -= fixed_dt;
        }

        process_input(window);

        glfwGetFramebufferSize(window, &w, &h);
        glViewport(0, 0, w, h);

        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0, w, 0, h, -1, 1);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        for (int i = 0; i < obj.size; ++i) {
            if (!obj.active[i]) continue;

            double screenX = (obj.pos[i].x / AU - camX) * camZoom + w / 2.0;
            double screenY = (obj.pos[i].y / AU - camY) * camZoom + h / 2.0;

            glPushMatrix();
            glTranslated(screenX, screenY, 0.0);

            double drawRadius = obj.radius[i] / AU * camZoom;
            if (drawRadius < 2.0) drawRadius = 2.0;

            drawCircle(static_cast<float>(drawRadius), 32);
            glPopMatrix();
        }

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}