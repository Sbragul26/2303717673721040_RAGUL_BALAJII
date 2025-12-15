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
    if(acceleration < EPS) return distance / max_velocity; // avoid div by zero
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
    freopen("Input_Milestone3_Testcase1.json","r",stdin);
    freopen("TestCase_3_1.json","w",stdout);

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

    // Add initial position as virtual die
    dies.push_back({sx, sy});
    dieAngles.push_back(curAngle);
    int start = n; // index of initial position

    // Precompute distances
    vector<vector<double>> dist(n+1, vector<double>(n+1));
    for(int i=0;i<=n;i++)
        for(int j=0;j<=n;j++)
            dist[i][j] = hypot(dies[i].first - dies[j].first,
                               dies[i].second - dies[j].second);

    // Precompute optimal rotation time between dies (assuming rotation only)
    vector<vector<double>> rotTime(n+1, vector<double>(n+1));
    for(int i=0;i<=n;i++){
        for(int j=0;j<n;j++){
            double da = angle_diff(dieAngles[i], dieAngles[j]);
            rotTime[i][j] = calculate_motion_time(da, camV, camA);
        }
    }

    int full_mask = (1<<n) - 1;
    vector<vector<double>> dp(1<<n, vector<double>(n, INF));
    vector<vector<int>> parent(1<<n, vector<int>(n, -1));

    // Initialize DP from start position
    for(int j=0;j<n;j++){
        double time = max(dist[start][j] / max(stageV, EPS), rotTime[start][j]);
        dp[1<<j][j] = time;
    }

    // Bitmask DP
    for(int mask=1; mask<=full_mask; mask++){
        for(int u=0; u<n; u++){
            if(!(mask & (1<<u))) continue;
            if(dp[mask][u] >= INF) continue;

            for(int v=0; v<n; v++){
                if(mask & (1<<v)) continue;
                int new_mask = mask | (1<<v);
                double tMove = calculate_motion_time(dist[u][v], stageV, stageA);
                double tRot  = rotTime[u][v];
                double new_time = dp[mask][u] + max(tMove, tRot);
                if(new_time < dp[new_mask][v]){
                    dp[new_mask][v] = new_time;
                    parent[new_mask][v] = u;
                }
            }
        }
    }

    // Find best end die
    double best_time = INF;
    int last = -1;
    for(int i=0;i<n;i++){
        if(dp[full_mask][i] < best_time){
            best_time = dp[full_mask][i];
            last = i;
        }
    }

    // Reconstruct path
    vector<int> order;
    int mask = full_mask;
    while(last != -1){
        order.push_back(last);
        int temp = parent[mask][last];
        mask ^= (1<<last);
        last = temp;
    }
    reverse(order.begin(), order.end());

    vector<pair<double,double>> path;
    path.push_back({sx, sy});
    for(int idx : order)
        path.push_back(dies[idx]);

    // Output
    json output;
    output["Path"] = json::array();
    for(auto [x, y] : path)
        output["Path"].push_back({x, y});
    output["TotalTime"] = round(best_time * 1000.0)/1000.0;

    cout << setw(2) << output << endl;
    return 0;
}
