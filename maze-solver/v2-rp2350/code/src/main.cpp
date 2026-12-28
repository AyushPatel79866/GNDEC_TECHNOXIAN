#include <Arduino.h>
#include <Wire.h>
#include <vector>
#include "config.h"
#include "motor.h"
#include "encoder.h"
#include "imu.h"
#include "button.h"
#include "tof_sensor.h"
#include "display.h"
#include "maze.h"
#include "motion.h"

using namespace maze;

enum SystemState {
    STATE_MENU,
    STATE_SOLVER,
    STATE_DIAGNOSTICS,
    STATE_CALIBRATION
};

static SystemState currentState = STATE_MENU;

void showMainMenu() {
    displayStatus("MICROMOUSE MENU",
                  "[B1] Start Maze Solver",
                  "[B2] Run Diagnostics",
                  "[B3] Calibrate 18cm");
}

void printPath(const std::vector<Pose>& path) {
    Serial.println("Computed shortest path:");
    for (size_t i = 0; i < path.size(); i++) {
        Serial.printf("Step %d: x=%d, y=%d, dir=%d\n", (int)i, path[i].x, path[i].y, (int)path[i].d);
    }
}

void runMazeSolverMode() {
    displayStatus("MAZE SOLVER", "Starting...", "Press B3 to Cancel");
    Serial.println("=== Starting Maze Exploration ===");
    delay(1000);

    maze::begin();
    startExploration();
    
    displayStatus("EXPLORE COMPLETE", "Planning Shortest", "Path to Goal...");
    Serial.println("Exploration finished. Computing shortest path...");

    const int goalX = MAZE_SIZE / 2;
    const int goalY = MAZE_SIZE / 2;

    std::vector<Pose> path = computeShortestPath(0, 0, goalX, goalY);

    if (path.empty()) {
        displayStatus("SOLVER ERROR", "No path found to", "Target Goal!", "[B2] Menu");
        Serial.println("No valid path found to goal!");
    } else {
        printPath(path);
        displayStatus("EXECUTING PATH", "Driving to Goal...", "Steps: " + String(path.size()));
        executePath(path);
        displayStatus("GOAL REACHED!", "Maze Solved Successfully!", "", "[B2] Main Menu");
        Serial.println("Path execution complete!");
    }

    while (!button2_pressed()) {
        delay(10);
    }
    currentState = STATE_MENU;
    showMainMenu();
}

void runDiagnosticsMode() {
    displayStatus("DIAGNOSTICS", "Live Sensor Read", "Press B3 to Exit");
    delay(500);

    while (!button3_pressed()) {
        imu_update();
        float heading = imu_get_heading();

        uint16_t l_perp, r_perp, f_mm;
        readToFProjectedDistance(l_perp, r_perp, f_mm);

        int32_t left_ticks = get_left_ticks();
        int32_t right_ticks = get_right_ticks();

        String line1 = "Yaw: " + String(heading, 1) + " deg";
        String line2 = "L:" + String(l_perp) + " F:" + String(f_mm) + " R:" + String(r_perp);
        String line3 = "LT:" + String(left_ticks) + " RT:" + String(right_ticks);

        displayStatus("DIAGNOSTICS", line1, line2, line3);
        delay(100);
    }

    currentState = STATE_MENU;
    showMainMenu();
    delay(300);
}

void runCalibrationMode() {
    displayStatus("CALIBRATION", "Drive 18cm (1 Cell)", "Press B1 to Start");
    delay(500);

    while (!button1_pressed() && !button3_pressed()) {
        delay(10);
    }

    if (button3_pressed()) {
        currentState = STATE_MENU;
        showMainMenu();
        return;
    }

    displayStatus("CALIBRATION", "Driving 18cm...", "Keep Clear!");
    reset_ticks();
    delay(500);

    move_forward_cm(CELL_SIZE_CM);

    int32_t l_ticks = get_left_ticks();
    int32_t r_ticks = get_right_ticks();
    float avg_ticks = (l_ticks + r_ticks) / 2.0f;
    float calc_ticks_per_cm = avg_ticks / 18.0f;

    Serial.printf("Left Ticks: %d, Right Ticks: %d, Avg: %.1f\n", l_ticks, r_ticks, avg_ticks);
    Serial.printf("Measured TICKS_PER_CM = %.2f\n", calc_ticks_per_cm);

    displayStatus("CALIB DONE",
                  "L:" + String(l_ticks) + " R:" + String(r_ticks),
                  "TICKS/CM: " + String(calc_ticks_per_cm, 1),
                  "[B2] Main Menu");

    while (!button2_pressed()) {
        delay(10);
    }

    currentState = STATE_MENU;
    showMainMenu();
    delay(300);
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("=== RP2350 Micromouse System Initializing ===");

    Wire.begin(SDA_PIN, SCL_PIN);
    
    initDisplay();
    button_init();
    motor_init();
    encoder_init();
    imu_init();
    initToFSensor();
    maze::begin();

    Serial.println("=== System Initialization Complete ===");
    showMainMenu();
}

void loop() {
    if (currentState == STATE_MENU) {
        if (button1_pressed()) {
            currentState = STATE_SOLVER;
            runMazeSolverMode();
        } else if (button2_pressed()) {
            currentState = STATE_DIAGNOSTICS;
            runDiagnosticsMode();
        } else if (button3_pressed()) {
            currentState = STATE_CALIBRATION;
            runCalibrationMode();
        }
    }
    delay(20);
}
