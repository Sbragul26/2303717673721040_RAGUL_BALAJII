#include <bits/stdc++.h>
#include <nlohmann/json.hpp>

using namespace std;
using json = nlohmann::json;

const double INF = 1e18;

pair<double, double> compute_centroid(const json &corners) {
    double cx = 0, cy = 0;
    for (auto &c : corners) {
        cx += c[0].get<double>();
        cy += c[1].get<double>();
    }
    int n = corners.size();
    return {cx / n, cy / n};
}

int main() {
   
    freopen("Input_Milestone2_Testcase4.json", "r", stdin);
    freopen("TestCase_2_4.json", "w", stdout);

    json input;
    cin >> input;

    double sx = input["InitialPosition"][0];
    double sy = input["InitialPosition"][1];
    double v  = input["StageVelocity"];

    vector<pair<double,double>> dies;
    for (auto &die : input["Dies"]) {
        dies.push_back(compute_centroid(die["Corners"]));
    }

    dies.insert(dies.begin(), {sx, sy});
    int n = dies.size();


    vector<vector<double>> dist(n, vector<double>(n));
    for(int i=0;i<n;i++)
        for(int j=0;j<n;j++)
            dist[i][j] = hypot(dies[i].first - dies[j].first,
                               dies[i].second - dies[j].second);


    int FULL = 1 << n;
    vector<vector<double>> dp(FULL, vector<double>(n, INF));
    vector<vector<int>> parent(FULL, vector<int>(n, -1));

    dp[1][0] = 0; 

    for(int mask=1; mask<FULL; mask++){
        for(int i=0;i<n;i++){
            if(!(mask & (1<<i))) continue;
            if(dp[mask][i]==INF) continue;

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

    double best = INF;
    int last = -1;
    int finalMask = FULL-1;
    for(int i=1;i<n;i++){
        if(dp[finalMask][i] < best){
            best = dp[finalMask][i];
            last = i;
        }
    }

  
    vector<pair<double,double>> path;
    int mask = finalMask;
    while(last != -1){
        path.push_back(dies[last]);
        int p = parent[mask][last];
        mask ^= (1<<last);
        last = p;
    }
    reverse(path.begin(), path.end());
    path.insert(path.begin(), dies[0]); 

    double totalTime = best / v;


    json output;
    output["Path"] = json::array();
    output["TotalTime"] = round(totalTime * 1000.0) / 1000.0; 

    for(auto &p : path)
        output["Path"].push_back({p.first, p.second});

    cout << setw(2) << output << endl;

    return 0;
}
