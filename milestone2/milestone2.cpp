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

    /* -------- TSP (distance only) -------- */

    int FULL = 1 << n;
    vector<vector<double>> dp(FULL, vector<double>(n, INF));
    vector<vector<int>> parent(FULL, vector<int>(n, -1));

    dp[1][0] = 0;

    for(int mask=1; mask<FULL; mask++){
        for(int i=0;i<n;i++){
            if(!(mask & (1<<i)) || dp[mask][i] == INF) continue;
            for(int j=1;j<n;j++){
                if(mask & (1<<j)) continue;
                int nmask = mask | (1<<j);
                double nd = dp[mask][i] + dist[i][j];
                if(nd < dp[nmask][j]){
                    dp[nmask][j] = nd;
                    parent[nmask][j] = i;
                }
            }
        }
    }

    int mask = FULL - 1, last = -1;
    double best = INF;
    for(int i=1;i<n;i++)
        if(dp[mask][i] < best)
            best = dp[mask][i], last = i;

    vector<int> order;
    while(last != -1){
        order.push_back(last);
        int p = parent[mask][last];
        mask ^= (1<<last);
        last = p;
    }
    reverse(order.begin(), order.end());
    order.insert(order.begin(), 0);

    /* -------- Accurate time computation -------- */

    double totalTime = 0;

    for(int k=1;k<order.size();k++){
        int i = order[k-1];
        int j = order[k];

        double moveDist = dist[i][j];

        // --- TILE LOGIC: allow 90-degree rotations ---
        double bestRot = INF;
        double chosenAngle = curAngle;

        for(int t=0;t<4;t++){
            double candidate = normalize_angle(dieAngles[j] + 90.0 * t);
            double d = angle_diff(curAngle, candidate);
            if(d < bestRot){
                bestRot = d;
                chosenAngle = candidate;
            }
        }

        double tStage = moveDist / stageV;
        double tCam   = bestRot  / camV;

        totalTime += max(tStage, tCam);
        curAngle = chosenAngle;
    }

    /* -------- Output -------- */

    json output;
    output["Path"] = json::array();
    for(int idx : order)
        output["Path"].push_back({dies[idx].first, dies[idx].second});

    output["TotalTime"] = round(totalTime * 1000.0) / 1000.0;

    cout << setw(2) << output << endl;
    return 0;
}
