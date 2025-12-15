#include <bits/stdc++.h>
#include <nlohmann/json.hpp>

using namespace std;
using json = nlohmann::json;

const double INF = 1e18;

int main() {

    freopen("Input_Milestone1_Testcase4.json", "r", stdin);
    freopen("TestCase_1_4.json", "w", stdout);

    json input;
    cin >> input;

    double sx = input["InitialPosition"][0];
    double sy = input["InitialPosition"][1];
    double v  = input["StageVelocity"];

    vector<pair<double, double>> dies;
    for (auto &die : input["Dies"]) {
        double cx = 0, cy = 0;
        for (auto &corner : die["Corners"]) {
            cx += corner[0].get<double>();
            cy += corner[1].get<double>();
        }
        dies.push_back({cx / 4.0, cy / 4.0});
    }

    int n = dies.size();

    vector<vector<double>> dist(n, vector<double>(n));
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            dist[i][j] = hypot(dies[i].first - dies[j].first,
                               dies[i].second - dies[j].second);

    vector<double> startDist(n);
    for (int i = 0; i < n; i++)
        startDist[i] = hypot(dies[i].first - sx,
                             dies[i].second - sy);

    int FULL = 1 << n;

    vector<vector<double>> dp(FULL, vector<double>(n, INF));
    vector<vector<int>> parent(FULL, vector<int>(n, -1));

    // Base cases
    for (int i = 0; i < n; i++)
        dp[1 << i][i] = startDist[i];

    // DP transitions
    for (int mask = 0; mask < FULL; mask++) {
        for (int i = 0; i < n; i++) {
            if (!(mask & (1 << i))) continue;
            if (dp[mask][i] == INF) continue;

            for (int j = 0; j < n; j++) {
                if (mask & (1 << j)) continue;

                int nmask = mask | (1 << j);
                double nd = dp[mask][i] + dist[i][j];

                if (nd < dp[nmask][j]) {
                    dp[nmask][j] = nd;
                    parent[nmask][j] = i;
                }
            }
        }
    }

    // Find best end
    double totalDist = INF;
    int last = -1;
    int finalMask = FULL - 1;

    for (int i = 0; i < n; i++) {
        if (dp[finalMask][i] < totalDist) {
            totalDist = dp[finalMask][i];
            last = i;
        }
    }

    // Reconstruct path
    vector<pair<double, double>> path;
    int mask = finalMask;
    while (last != -1) {
        path.push_back(dies[last]);
        int p = parent[mask][last];
        mask ^= (1 << last);
        last = p;
    }
    reverse(path.begin(), path.end());

    // ---- Precision handling ----
    double totalTime = totalDist / v;
    totalTime = round(totalTime * 1000.0) / 1000.0;  // 3 decimals

    json output;
    output["TotalTime"] = totalTime;
    output["Path"] = json::array();

    for (auto &p : path) {
        long long x = llround(p.first);
        long long y = llround(p.second);
        output["Path"].push_back({x, y});
    }

    cout << output << endl;
    return 0;
}
