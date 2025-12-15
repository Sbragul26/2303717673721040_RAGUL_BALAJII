#include <bits/stdc++.h>
#include <nlohmann/json.hpp>

using namespace std;
using json = nlohmann::json;

int main() {

    freopen("Input_Milestone1_Testcase4.json", "r", stdin);
    freopen("output4.json", "w", stdout);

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

    vector<bool> visited(n, false);
    vector<pair<double, double>> path;

    double cx = sx, cy = sy;
    double totalDist = 0.0;

    for (int step = 0; step < n; step++) {
        double best = INT_MAX;
        int idx = -1;

        for (int i = 0; i < n; i++) {
            if (!visited[i]) {
                double d = hypot(dies[i].first - cx,dies[i].second - cy);
                if (d < best) {
                    best = d;
                    idx = i;
                }
            }
        }

        visited[idx] = true;
        totalDist += best;
        cx = dies[idx].first;
        cy = dies[idx].second;
        path.push_back(dies[idx]);
    }

    double totalTime = totalDist / v;

    json output;
    output["Result"]["TotalDistance"] = totalDist;
    output["Result"]["TotalTime"]     = totalTime;
    output["Result"]["Path"]          = json::array();

    for (auto &p : path) {
        output["Result"]["Path"].push_back({
            {"X", p.first},
            {"Y", p.second}
        });
    }

    cout << fixed << setprecision(3) << output << "\n";

    return 0;
}
