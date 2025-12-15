#include <bits/stdc++.h>
#include <nlohmann/json.hpp>

using namespace std;
using json = nlohmann::json;

const double INF = 1e18;

double deg(double x) {
    return x * 180.0 / M_PI;
}

double angDiff(double a, double b) {
    double d = fabs(a - b);
    return min(d, 360.0 - d);
}

int main() {

    freopen("Input_Milestone2_Testcase4.json", "r", stdin);
    freopen("TestCase_2_4.json", "w", stdout);

    json input;
    cin >> input;

    // ---- Read inputs ----
    double sx = input["InitialPosition"][0];
    double sy = input["InitialPosition"][1];
    double initAngle = input["InitialAngle"];
    double vs = input["StageVelocity"];
    double vc = input["CameraVelocity"];

    vector<pair<double,double>> dies;
    for (auto &die : input["Dies"]) {
        double cx = 0, cy = 0;
        for (auto &c : die["Corners"]) {
            cx += c[0].get<double>();
            cy += c[1].get<double>();
        }
        dies.push_back({cx / 4.0, cy / 4.0});
    }

    int n = dies.size();

    // ---- Precompute distances & angles ----
    vector<vector<double>> dist(n, vector<double>(n));
    vector<vector<double>> ang(n, vector<double>(n));
    vector<double> startDist(n), startAng(n);

    for (int i = 0; i < n; i++) {
        startDist[i] = hypot(dies[i].first - sx,
                             dies[i].second - sy);
        startAng[i] = deg(atan2(dies[i].second - sy,
                                dies[i].first - sx));

        for (int j = 0; j < n; j++) {
            dist[i][j] = hypot(dies[i].first - dies[j].first,
                               dies[i].second - dies[j].second);
            ang[i][j] = deg(atan2(dies[j].second - dies[i].second,
                                  dies[j].first - dies[i].first));
        }
    }

    // ---- DP (TSP with time cost) ----
    int FULL = 1 << n;
    vector<vector<double>> dp(FULL, vector<double>(n, INF));
    vector<vector<int>> parent(FULL, vector<int>(n, -1));

    // Base cases
    for (int i = 0; i < n; i++) {
        dp[1 << i][i] =
            startDist[i] / vs +
            angDiff(startAng[i], initAngle) / vc;
    }

    // Transitions
    for (int mask = 1; mask < FULL; mask++) {
        for (int i = 0; i < n; i++) {
            if (!(mask & (1 << i))) continue;
            int pm = mask ^ (1 << i);
            if (pm == 0) continue;

            for (int j = 0; j < n; j++) {
                if (!(pm & (1 << j))) continue;

                double val = dp[pm][j]
                    + dist[j][i] / vs
                    + angDiff(ang[j][i], ang[j][j]) / vc;

                if (val < dp[mask][i]) {
                    dp[mask][i] = val;
                    parent[mask][i] = j;
                }
            }
        }
    }

    // ---- Find best end ----
    double best = INF;
    int last = -1;
    int finalMask = FULL - 1;

    for (int i = 0; i < n; i++) {
        if (dp[finalMask][i] < best) {
            best = dp[finalMask][i];
            last = i;
        }
    }

    // ---- Reconstruct path ----
    vector<pair<double,double>> path;
    int mask = finalMask;
    while (last != -1) {
        path.push_back(dies[last]);
        int p = parent[mask][last];
        mask ^= (1 << last);
        last = p;
    }
    reverse(path.begin(), path.end());

    // ---- Precision handling ----
    best = round(best * 1000.0) / 1000.0;

    // ---- Output JSON ----
    json output;
    output["TotalTime"] = best;
    output["Path"] = json::array();

    for (auto &p : path) {
        output["Path"].push_back({
            llround(p.first),
            llround(p.second)
        });
    }

    cout << output << endl;
    return 0;
}
