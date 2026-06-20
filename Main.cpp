#include <iostream>
#include <string>
#include <queue>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include "API.h"
#include "Main.h"

void log(const std::string& text) {
    std::cerr << text << std::endl;
}

// Custom hash for Coord to use in unordered_map
struct CoordHash {
    std::size_t operator()(const Coord& c) const {
        return std::hash<int>()(c.x) ^ (std::hash<int>()(c.y) << 1);
    }
};

bool isGoal(int x, int y, int width, int height) {
    bool isXCenter = (x == (width - 1) / 2) || (x == width / 2);
    bool isYCenter = (y == (height - 1) / 2) || (y == height / 2);
    return isXCenter && isYCenter;
}

double heuristic(int x, int y, int width, int height) {
    // Find distance to the closest center cell
    int targetX1 = (width - 1) / 2;
    int targetX2 = width / 2;
    int targetY1 = (height - 1) / 2;
    int targetY2 = height / 2;

    int dx = 0;
    if (x < targetX1) dx = targetX1 - x;
    else if (x > targetX2) dx = x - targetX2;

    int dy = 0;
    if (y < targetY1) dy = targetY1 - y;
    else if (y > targetY2) dy = y - targetY2;

    return dx + dy;
}

void updateWalls(MazeState& maze, int x, int y, char dir, bool front, bool right, bool left) {
    // Map relative sensors to absolute walls based on current direction
    bool wallNorth = false, wallEast = false, wallSouth = false, wallWest = false;

    if (dir == 'N') {
        wallNorth = front; wallEast = right; wallWest = left;
    } else if (dir == 'E') {
        wallEast = front; wallSouth = right; wallNorth = left;
    } else if (dir == 'S') {
        wallSouth = front; wallWest = right; wallEast = left;
    } else if (dir == 'W') {
        wallWest = front; wallNorth = right; wallSouth = left;
    }

    if (wallNorth) {
        maze.wallNorth[x][y] = true;
        if (y + 1 < maze.height) maze.wallSouth[x][y + 1] = true;
        API::setWall(x, y, 'n');
    }
    if (wallEast) {
        maze.wallEast[x][y] = true;
        if (x + 1 < maze.width) maze.wallWest[x + 1][y] = true;
        API::setWall(x, y, 'e');
    }
    if (wallSouth) {
        maze.wallSouth[x][y] = true;
        if (y > 0) maze.wallNorth[x][y - 1] = true;
        API::setWall(x, y, 's');
    }
    if (wallWest) {
        maze.wallWest[x][y] = true;
        if (x > 0) maze.wallEast[x - 1][y] = true;
        API::setWall(x, y, 'w');
    }
}

std::vector<Coord> reconstructPath(const std::vector<AStarNode>& closed_list, int current_idx) {
    std::vector<Coord> path;
    int curr = current_idx;
    while (curr != -1) {
        path.push_back(closed_list[curr].coord);
        curr = closed_list[curr].parent_idx;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<Coord> aStar(const MazeState& maze, int startX, int startY) {
    using PQ = std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>>;
    PQ open_list;
    std::vector<AStarNode> closed_list;

    std::unordered_map<Coord, int, CoordHash> closed_map;
    std::unordered_map<Coord, double, CoordHash> open_costs;

    AStarNode start_node{ {startX, startY}, 0.0, heuristic(startX, startY, maze.width, maze.height), -1 };
    open_list.push(start_node);
    open_costs[start_node.coord] = 0.0;

    while (!open_list.empty()) {
        AStarNode current = open_list.top();
        open_list.pop();

        if (closed_map.count(current.coord)) continue;
        if (open_costs.count(current.coord) && open_costs[current.coord] < current.g_cost) continue;

        int current_idx = static_cast<int>(closed_list.size());
        closed_list.push_back(current);
        closed_map[current.coord] = current_idx;

        if (isGoal(current.coord.x, current.coord.y, maze.width, maze.height)) {
            return reconstructPath(closed_list, current_idx);
        }

        // Neighbors checking
        int cx = current.coord.x;
        int cy = current.coord.y;
        std::vector<Coord> neighbors;

        if (!maze.wallNorth[cx][cy] && cy + 1 < maze.height) neighbors.push_back({cx, cy + 1});
        if (!maze.wallEast[cx][cy]  && cx + 1 < maze.width)  neighbors.push_back({cx + 1, cy});
        if (!maze.wallSouth[cx][cy] && cy > 0)               neighbors.push_back({cx, cy - 1});
        if (!maze.wallWest[cx][cy]  && cx > 0)               neighbors.push_back({cx - 1, cy});

        for (const auto& neighbor_coord : neighbors) {
            if (closed_map.count(neighbor_coord)) continue;

            double new_g = current.g_cost + 1.0;

            if (!open_costs.count(neighbor_coord) || new_g < open_costs[neighbor_coord]) {
                open_costs[neighbor_coord] = new_g;
                AStarNode neighbor_node{
                    neighbor_coord,
                    new_g,
                    heuristic(neighbor_coord.x, neighbor_coord.y, maze.width, maze.height),
                    current_idx
                };
                open_list.push(neighbor_node);
            }
        }
    }

    return {}; // No path found
}

char getNextDirection(int currX, int currY, int nextX, int nextY) {
    if (nextY > currY) return 'N';
    if (nextX > currX) return 'E';
    if (nextY < currY) return 'S';
    if (nextX < currX) return 'W';
    return 'N'; // Fallback
}

void turnTo(char& currentDir, char targetDir) {
    if (currentDir == targetDir) return;
    
    // Check left turn
    char leftDir;
    if (currentDir == 'N') leftDir = 'W';
    else if (currentDir == 'W') leftDir = 'S';
    else if (currentDir == 'S') leftDir = 'E';
    else /*'E'*/ leftDir = 'N';

    if (targetDir == leftDir) {
        API::turnLeft();
        currentDir = targetDir;
        return;
    }

    // Check right turn
    char rightDir;
    if (currentDir == 'N') rightDir = 'E';
    else if (currentDir == 'E') rightDir = 'S';
    else if (currentDir == 'S') rightDir = 'W';
    else /*'W'*/ rightDir = 'N';

    if (targetDir == rightDir) {
        API::turnRight();
        currentDir = targetDir;
        return;
    }

    // Must be behind
    API::turnRight();
    API::turnRight();
    currentDir = targetDir;
}

int main(int argc, char* argv[]) {
    log("A* Mouse Running...");
    
    int width = API::mazeWidth();
    int height = API::mazeHeight();
    MazeState maze(width, height);

    int mouseX = 0;
    int mouseY = 0;
    char mouseDir = 'N'; // Mouse starts facing North

    while (true) {
        // 1. Read sensors
        bool front = API::wallFront();
        bool right = API::wallRight();
        bool left  = API::wallLeft();

        // 2. Update walls based on sensors
        updateWalls(maze, mouseX, mouseY, mouseDir, front, right, left);

        // 3. Check if reached goal
        if (isGoal(mouseX, mouseY, width, height)) {
            log("Goal Reached!");
            API::setColor(mouseX, mouseY, 'G'); // Color the goal cell green
            break;
        }

        // 4. Run A* to find path
        std::vector<Coord> path = aStar(maze, mouseX, mouseY);

        if (path.empty() || path.size() < 2) {
            log("No path found! Trapped.");
            break; // No path to goal
        }

        // 5. Extract next step (path[0] is current, path[1] is next)
        Coord nextStep = path[1];

        // 6. Turn mouse to required direction
        char targetDir = getNextDirection(mouseX, mouseY, nextStep.x, nextStep.y);
        turnTo(mouseDir, targetDir);

        // 7. Move mouse forward
        API::moveForward();

        // 8. Update coordinates
        mouseX = nextStep.x;
        mouseY = nextStep.y;

        // Optionally, color the path
        API::setColor(mouseX, mouseY, 'Y');
    }

    return 0;
}
