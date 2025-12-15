#include <bits/stdc++.h>
#include <nlohmann/json.hpp>

using namespace std;
using json = nlohmann::json;

const double INF = 1e18;
const double EPS = 1e-9;

pair<double,double> compute_centroid(const json &corners){
    double cx = 0, cy = 0;
    for(auto &c : corners){
        cx += c[0].get<double>();
        cy += c[1].get<double>();
    }
    return {cx / corners.size(), cy / corners.size()};
}

double normalize_angle(double a){
    while(a < 0) a += 360;
    while(a >= 360) a -= 360;
    return a;
}

double angle_diff(double a, double b){
    double d = fabs(a - b);
    return d > 180 ? 360 - d : d;
}

double die_angle(const json &corners){
    double dx = corners[1][0].get<double>() - corners[0][0].get<double>();
    double dy = corners[1][1].get<double>() - corners[0][1].get<double>();
    return normalize_angle(atan2(dy, dx) * 180.0 / M_PI);
}

double calculate_motion_time(double distance, double max_velocity, double acceleration){
    if(distance < EPS) return 0.0;
    
    double t_accel = max_velocity / acceleration;
    double d_accel = 0.5 * acceleration * t_accel * t_accel;
    
    if(2 * d_accel <= distance){
        double d_cruise = distance - 2 * d_accel;
        double t_cruise = d_cruise / max_velocity;
        return 2 * t_accel + t_cruise;
    } else {
        double t_half = sqrt(distance / acceleration);
        return 2 * t_half;
    }
}

int main(){
    freopen("Input_Milestone3_Testcase2.json","r",stdin);
    freopen("TestCase_3_2.json","w",stdout);

    json input;
    cin >> input;

    double sx = input["InitialPosition"][0];
    double sy = input["InitialPosition"][1];
    double curAngle = normalize_angle(input["InitialAngle"]);

    double stageV = input["StageVelocity"];
    double stageA = input["StageAcceleration"];
    double camV   = input["CameraVelocity"];
    double camA   = input["CameraAcceleration"];

    vector<pair<double,double>> dies;
    vector<double> dieAngles;

    for(auto &d : input["Dies"]){
        dies.push_back(compute_centroid(d["Corners"]));
        dieAngles.push_back(die_angle(d["Corners"]));
    }

    int n = dies.size();

    // Use map-based DP for memory efficiency
    // State: (visited_mask, current_die, current_rotation)
    map<tuple<long long, int, int>, double> dp;
    map<tuple<long long, int, int>, tuple<long long, int, int>> parent;

    // Initial state: at initial position with initial angle
    // We use a virtual die at index n for the initial position
    long long initial_mask = 0;
    dp[{initial_mask, n, 0}] = 0;

    // Store initial position
    dies.push_back({sx, sy});
    dieAngles.push_back(curAngle);

    // Precompute distances
    vector<vector<double>> dist(n+1, vector<double>(n+1));
    for(int i=0;i<=n;i++)
        for(int j=0;j<=n;j++)
            dist[i][j] = hypot(dies[i].first - dies[j].first,
                               dies[i].second - dies[j].second);

    // BFS-style DP
    priority_queue<tuple<double, long long, int, int>, 
                   vector<tuple<double, long long, int, int>>,
                   greater<tuple<double, long long, int, int>>> pq;
    
    pq.push({0, initial_mask, n, 0});

    long long full_mask = (1LL << n) - 1;
    double best_time = INF;
    tuple<long long, int, int> best_state;

    while(!pq.empty()){
        auto [curr_time, mask, i, rot_i] = pq.top();
        pq.pop();

        auto state = make_tuple(mask, i, rot_i);
        if(dp.count(state) && dp[state] < curr_time - EPS) continue;

        // Check if all dies visited
        if(mask == full_mask && i < n){
            if(curr_time < best_time){
                best_time = curr_time;
                best_state = state;
            }
            continue;
        }

        double angle_i = normalize_angle(dieAngles[i] + 90.0 * rot_i);

        // Try visiting each unvisited die
        for(int j=0; j<n; j++){
            if(mask & (1LL << j)) continue;

            long long new_mask = mask | (1LL << j);
            double moveDist = dist[i][j];
            double tStage = calculate_motion_time(moveDist, stageV, stageA);

            // Try all 4 rotations
            for(int rot_j=0; rot_j<4; rot_j++){
                double angle_j = normalize_angle(dieAngles[j] + 90.0 * rot_j);
                double rotDiff = angle_diff(angle_i, angle_j);
                double tCam = calculate_motion_time(rotDiff, camV, camA);

                double new_time = curr_time + max(tStage, tCam);
                auto new_state = make_tuple(new_mask, j, rot_j);

                if(!dp.count(new_state) || new_time < dp[new_state] - EPS){
                    dp[new_state] = new_time;
                    parent[new_state] = state;
                    pq.push({new_time, new_mask, j, rot_j});
                }
            }
        }
    }

    // Reconstruct path
    vector<pair<double,double>> path;
    path.push_back({sx, sy});

    if(best_time < INF){
        vector<int> order;
        auto curr = best_state;
        
        while(parent.count(curr)){
            auto [mask, die_idx, rot] = curr;
            if(die_idx < n) order.push_back(die_idx);
            curr = parent[curr];
        }
        
        reverse(order.begin(), order.end());
        
        for(int idx : order){
            path.push_back(dies[idx]);
        }
    }

    // Generate output
    json output;
    output["Path"] = json::array();
    for(auto [x, y] : path){
        output["Path"].push_back({x, y});
    }

    output["TotalTime"] = round(best_time * 1000.0) / 1000.0;

    cout << setw(2) << output << endl;
    return 0;
}