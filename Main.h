#pragma once

#include <vector>
#include <string>

// Coordinate struct
struct Coord {
    int x;
    int y;
    bool operator==(const Coord& other) const {
        return x == other.x && y == other.y;
    }
};

// Node for A* search
struct AStarNode {
    Coord coord;
    double g_cost;
    double h_cost;
    int parent_idx;

    double f() const { return g_cost + h_cost; }

    // Min-heap comparison based on f_cost
    bool operator>(const AStarNode& other) const {
        return f() > other.f();
    }
};

// Maze State tracking
struct MazeState {
    int width;
    int height;
    // Arrays to track if there is a wall in a specific direction from a cell (x,y)
    std::vector<std::vector<bool>> wallNorth;
    std::vector<std::vector<bool>> wallEast;
    std::vector<std::vector<bool>> wallSouth;
    std::vector<std::vector<bool>> wallWest;

    MazeState(int w, int h) : width(w), height(h) {
        wallNorth.assign(w, std::vector<bool>(h, false));
        wallEast.assign(w, std::vector<bool>(h, false));
        wallSouth.assign(w, std::vector<bool>(h, false));
        wallWest.assign(w, std::vector<bool>(h, false));
        
        // Setup border walls
        for (int i = 0; i < w; ++i) {
            wallSouth[i][0] = true;
            wallNorth[i][h - 1] = true;
        }
        for (int j = 0; j < h; ++j) {
            wallWest[0][j] = true;
            wallEast[w - 1][j] = true;
        }
    }
};

// Function Declarations
void log(const std::string& text);
bool isGoal(int x, int y, int width, int height);
double heuristic(int x, int y, int width, int height);
void updateWalls(MazeState& maze, int x, int y, char dir, bool front, bool right, bool left);
std::vector<Coord> aStar(const MazeState& maze, int startX, int startY);
char getNextDirection(int currX, int currY, int nextX, int nextY);
void turnTo(char& currentDir, char targetDir);
