#include <bits/stdc++.h>
#include <nlohmann/json.hpp>

using namespace std;
using json = nlohmann::json;

const double INF = 1e18;

/* ---------------- Geometry ---------------- */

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

/* ---------------- Main ---------------- */

int main(){

    freopen("Input_Milestone2_Testcase4.json","r",stdin);
    freopen("TestCase_2_4.json","w",stdout);

    json input;
    cin >> input;

    double sx = input["InitialPosition"][0];
    double sy = input["InitialPosition"][1];
    double curAngle = normalize_angle(input["InitialAngle"]);

    double stageV = input["StageVelocity"];
    double camV   = input["CameraVelocity"];

    vector<pair<double,double>> dies;
    vector<double> dieAngles;

    for(auto &d : input["Dies"]){
        dies.push_back(compute_centroid(d["Corners"]));
        dieAngles.push_back(die_angle(d["Corners"]));
    }

    dies.insert(dies.begin(), {sx, sy});
    dieAngles.insert(dieAngles.begin(), curAngle);

    int n = dies.size();

    vector<vector<double>> dist(n, vector<double>(n));
    for(int i=0;i<n;i++)
        for(int j=0;j<n;j++)
            dist[i][j] = hypot(dies[i].first - dies[j].first,
                               dies[i].second - dies[j].second);

    /* -------- TSP with TIME optimization (angle-aware) -------- */

    int FULL = 1 << n;
    // dp[mask][i][rot] = min time to visit cities in mask, ending at i with rotation rot (0-3)
    vector<vector<vector<double>>> dp(FULL, vector<vector<double>>(n, vector<double>(4, INF)));
    vector<vector<vector<pair<int,int>>>> parent(FULL, vector<vector<pair<int,int>>>(n, vector<pair<int,int>>(4, {-1,-1})));

    // Start at position 0 (initial position) with initial angle
    // For position 0, rotation doesn't matter, so we only initialize rot=0
    dp[1][0][0] = 0;

    for(int mask=1; mask<FULL; mask++){
        for(int i=0;i<n;i++){
            if(!(mask & (1<<i))) continue;
            
            for(int rot_i=0; rot_i<4; rot_i++){
                if(dp[mask][i][rot_i] >= INF - 1) continue;
                
                double angle_i = normalize_angle(dieAngles[i] + 90.0 * rot_i);
                
                for(int j=1;j<n;j++){  // j starts from 1 (skip initial position)
                    if(mask & (1<<j)) continue;
                    
                    int nmask = mask | (1<<j);
                    double moveDist = dist[i][j];
                    double tStage = moveDist / stageV;
                    
                    // Try all 4 rotations for die j
                    for(int rot_j=0; rot_j<4; rot_j++){
                        double angle_j = normalize_angle(dieAngles[j] + 90.0 * rot_j);
                        double rotDiff = angle_diff(angle_i, angle_j);
                        double tCam = rotDiff / camV;
                        
                        double tTotal = dp[mask][i][rot_i] + max(tStage, tCam);
                        
                        if(tTotal < dp[nmask][j][rot_j]){
                            dp[nmask][j][rot_j] = tTotal;
                            parent[nmask][j][rot_j] = {i, rot_i};
                        }
                    }
                }
            }
        }
    }

    int mask = FULL - 1, last = -1, lastRot = -1;
    double best = INF;
    for(int i=1;i<n;i++){  // Find best ending position among actual dies (not initial pos)
        for(int r=0;r<4;r++){
            if(dp[mask][i][r] < best){
                best = dp[mask][i][r];
                last = i;
                lastRot = r;
            }
        }
    }

    vector<int> order;
    vector<int> rotations;
    
    // Reconstruct path
    while(last != -1 && last != 0){  // Stop when we reach initial position (0) or end
        order.push_back(last);
        rotations.push_back(lastRot);
        auto [p, pRot] = parent[mask][last][lastRot];
        mask ^= (1<<last);
        last = p;
        lastRot = pRot;
    }
    
    reverse(order.begin(), order.end());
    reverse(rotations.begin(), rotations.end());
    
    // Add initial position at the start
    order.insert(order.begin(), 0);
    rotations.insert(rotations.begin(), 0);

    /* -------- Output -------- */

    json output;
    output["Path"] = json::array();
    for(int idx : order)
        output["Path"].push_back({dies[idx].first, dies[idx].second});

    output["TotalTime"] = round(best * 1000.0) / 1000.0;

    cout << setw(2) << output << endl;
    return 0;
}