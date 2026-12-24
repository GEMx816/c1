// 第11题  校园配送机器人寻路系统
// 只使用标准 C++。控制台输入输出使用 UTF-8。
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <cstdlib>
#ifdef _WIN32
#include <direct.h>
#include <windows.h>
#else
#include <unistd.h>
#endif
using namespace std;

const int N = 5;
const int COUNT = N * N;
const int INF = 999; // 25 个格子组成的最短路最多走 24 步
const int dr[4] = {-1, 0, 1, 0};
const int dc[4] = {0, 1, 0, -1};

// 编号 = 行 * 5 + 列。起终点单独记录，所以可以重合。
class Map {
public:
    string grid[N];
    int start = 0, goal = 4;

    bool canWalk(int r, int c) const {
        if (r < 0 || r >= N || c < 0 || c >= N) return false;
        return grid[r][c] == '.';
    }
};

struct Result {
    int steps = -1;  // -1 表示没有路
    int nodes = 0;   // 首次取出并处理的格子数
    int path[COUNT] = {}; // 下标 0 是起点，最后一个下标是 steps
};

int distanceTo(int a, int b) {
    return abs(a / N - b / N) + abs(a % N - b % N);
}

// 1. A* 搜索。地图很小，每一轮直接检查 25 个格子。
Result aStar(const Map& m) {
    Result ans;
    int g[COUNT], parent[COUNT];
    bool done[COUNT] = {};
    for (int i = 0; i < COUNT; i++) {
        g[i] = INF;
        parent[i] = -1;
    }
    g[m.start] = 0;
    while (true) {
        int cur = -1, bestF = INF, bestH = INF;
        // 先比 f，再比 h。完全相同时，保留最先遇到的较小编号。
        for (int i = 0; i < COUNT; i++) {
            if (done[i] || g[i] == INF) continue;
            int h = distanceTo(i, m.goal);
            int f = g[i] + h;
            if (f < bestF || (f == bestF && h < bestH)) {
                cur = i;
                bestF = f;
                bestH = h;
            }
        }
        if (cur == -1) return ans; // 候选已用完
        done[cur] = true;
        ans.nodes++;
        if (cur == m.goal) {
            // 从终点沿前驱倒着走，直接从数组末尾向前填。
            ans.steps = g[cur];
            for (int i = ans.steps; i >= 0; i--) {
                ans.path[i] = cur;
                cur = parent[cur];
            }
            return ans;
        }
        for (int k = 0; k < 4; k++) {
            int r = cur / N + dr[k], c = cur % N + dc[k];
            if (!m.canWalk(r,c)) continue;
            int next = r * N + c;
            if (!done[next] && g[cur] + 1 < g[next]) {
                g[next] = g[cur] + 1;
                parent[next] = cur;
            }
        }
    }
}

// 2. BFS 不读 A* 的距离或前驱。每格第一次入队就标记距离。
int bfs(const Map& m) {
    int q[COUNT], dist[COUNT];
    for (int i = 0; i < COUNT; i++) dist[i] = -1;
    int head = 0, tail = 0;
    dist[m.start] = 0;
    q[tail++] = m.start;
    while (head < tail) {
        int cur = q[head++];
        if (cur == m.goal) return dist[cur];
        for (int k = 0; k < 4; k++) {
            int r = cur / N + dr[k], c = cur % N + dc[k];
            if (!m.canWalk(r,c)) continue;
            int next = r * N + c;
            if (dist[next] == -1) {
                dist[next] = dist[cur] + 1;
                q[tail++] = next;
            }
        }
    }
    return -1;
}

// 3. 最短距离相等以外，还要检查起终点、每一格和每一步。
bool checkPath(const Map& m, const Result& a) {
    if (a.steps != bfs(m)) return false;
    if (a.steps == -1) return true;
    if (a.path[0] != m.start || a.path[a.steps] != m.goal) return false;
    for (int i = 0; i <= a.steps; i++) {
        int id = a.path[i];
        if (id < 0 || id >= COUNT || !m.canWalk(id / N, id % N)) return false;
        if (i > 0 && distanceTo(a.path[i-1],id) != 1) return false;
    }
    return true;
}

void show(const Map& m, const Result& a) {
    Map picture = m; // 在副本上画路线，不改变原来的障碍
    for (int i = 1; i < a.steps; i++) {
        int p = a.path[i];
        picture.grid[p/N][p%N] = '*';
    }
    picture.grid[m.start/N][m.start%N] = 'S';
    picture.grid[m.goal/N][m.goal%N] = m.start == m.goal ? 'B' : 'G';
    cout << "\n      0  1  2  3  4\n";
    for (int r = 0; r < N; r++) {
        cout << "   " << r << "  ";
        for (int c = 0; c < N; c++) cout << picture.grid[r][c] << "  ";
        cout << '\n';
    }
    cout << "S 起点  G 终点  B 同一位置  # 障碍  . 空地  * 路线\n";
    if (a.steps == -1) cout << "A* 无法到达";
    else cout << "A* 最短步数 " << a.steps;
    cout << "    搜索节点数 " << a.nodes << '\n';
    if (a.steps >= 0) {
        cout << "路线";
        for (int i = 0; i <= a.steps; i++) {
            if (i == 8 || i == 16 || i == 24) cout << "\n    ";
            cout << " (" << a.path[i]/N << ',' << a.path[i]%N << ')';
        }
        cout << '\n';
    }
}

// 4. 前六行是地图和起终点。读入后先检查，再交给搜索函数。
bool readMap(istream& in, Map& m) {
    for (int i = 0; i < N; i++) {
        if (!(in >> m.grid[i]) || m.grid[i].size() != N) return false;
        for (int j = 0; j < N; j++)
            if (m.grid[i][j] != '.' && m.grid[i][j] != '#') return false;
    }
    if (!(in >> m.start >> m.goal)) return false;
    if (m.start < 0 || m.start >= COUNT || m.goal < 0 || m.goal >= COUNT) return false;
    return m.canWalk(m.start/N,m.start%N) && m.canWalk(m.goal/N,m.goal%N);
}

// 每行的前八列是地图名、五行网格和起终点。后面的结果列不参与寻路。
bool loadMap(int index, Map& m) {
    ifstream in("cases.csv");
    string line, name;
    if (!getline(in,line)) return false; // 跳过表头
    for (int i = 0; i <= index; i++)
        if (!getline(in,line)) return false;
    for (char& ch : line)
        if (ch == ',') ch = ' ';
    istringstream row(line);
    Map tmp;
    if (!(row >> name) || !readMap(row,tmp)) return false;
    m = tmp;
    return true;
}

bool saveTask(string file, const Map& m, const Result& a) {
    ofstream out(file);
    for (int i = 0; i < N; i++) out << m.grid[i] << '\n';
    out << m.start << ' ' << m.goal << '\n';
    int status = a.steps < 0 ? 2 : 1;
    out << status << ' ' << a.steps << ' ' << a.nodes << '\n';
    out << a.steps + 1;
    for (int i = 0; i <= a.steps; i++) out << ' ' << a.path[i];
    out << '\n';
    out.close();
    return !out.fail();
}

bool loadTask(string file, Map& m, Result& a) {
    ifstream in(file);
    Map tmp;
    Result saved;
    int status, count;
    if (!readMap(in,tmp)) return false;
    if (!(in >> status >> saved.steps >> saved.nodes >> count)) return false;
    if (count < 0 || count > COUNT || saved.steps != count-1) return false;
    if (status != (count == 0 ? 2 : 1)) return false;
    for (int i = 0; i < count; i++)
        if (!(in >> saved.path[i])) return false;
    string extra;
    if (in >> extra || !checkPath(tmp,saved)) return false;
    if (saved.nodes != aStar(tmp).nodes) return false;
    m = tmp; // 所有检查通过后再替换，读档失败时保持当前结果
    a = saved;
    return true;
}

// 5. 编辑操作、行号和列号用空格分隔。例如 1 3 2 表示在 (3,2) 加墙。
bool edit(Map& m) {
    cout << "1 加障碍  2 移除障碍  3 改起点  4 改终点\n操作 行 列 > ";
    string line, extra;
    getline(cin,line);
    istringstream in(line);
    int op,r,c;
    if (!(in >> op >> r >> c) || in >> extra || op < 1 || op > 4 ||
        r < 0 || r >= N || c < 0 || c >= N) {
        cout << "输入错误。示例 1 3 2，行列范围为 0 至 4。\n";
        return false;
    }
    int id = r*N+c;
    if (op == 1 && (id == m.start || id == m.goal)) {
        cout << "不能在起点或终点加障碍。\n";
        return false;
    }
    if (op >= 3 && !m.canWalk(r,c)) {
        cout << "起终点不能放在障碍上。\n";
        return false;
    }
    if (op == 1) m.grid[r][c] = '#';
    if (op == 2) m.grid[r][c] = '.';
    if (op == 3) m.start = id;
    if (op == 4) m.goal = id;
    return true;
}

const string names[] = {"empty","campus","corridor","blocked","same","detour"};

// 用这六张地图复现实验。expected 只用于检查，不参与寻路。
int testAll() {
    int expected[] = {4,10,16,-1,0,12};
    int passed = 0;
    cout << "case,row0,row1,row2,row3,row4,start,goal,expected,astar_steps,nodes,bfs_steps,check\n";
    for (int i = 0; i < 6; i++) {
        Map m;
        if (!loadMap(i,m)) {
            cerr << "地图读取失败 " << names[i] << '\n';
            return 1;
        }
        Result a = aStar(m);
        int length = bfs(m);
        bool ok = checkPath(m,a) && a.steps == expected[i];
        if (ok) passed++;
        cout << names[i] << ',';
        for (int r = 0; r < N; r++) cout << m.grid[r] << ',';
        cout << m.start << ',' << m.goal << ',' << expected[i] << ','
             << a.steps << ',' << a.nodes << ',' << length << ',' << (ok ? "PASS" : "FAIL") << '\n';
    }
    return passed == 6 ? 0 : 1;
}

int main(int argc, char* argv[]) {
    // 运行时和存档时统一使用旁边的测试数据目录。
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    if (!ifstream("cases.csv")) _wchdir(L"../测试数据与结果");
#else
    if (!ifstream("cases.csv")) chdir("../测试数据与结果");
#endif
    if (argc == 2 && string(argv[1]) == "--test") return testAll();
    Map m;
    if (!loadMap(1,m)) {
        cerr << "请完整解压，并检查测试数据与结果文件夹的 cases.csv。\n";
        return 1;
    }
    cout << "校园配送机器人寻路系统    第 11 题\n";
    Result a = aStar(m);
    show(m,a);
    string cmd;
    while (true) {
        cout << "\n1 编辑地图   2 重新寻路   3 BFS 核对   4 查看结果\n"
             << "5 保存任务   6 读取任务   7 切换地图   0 退出\n请选择 > ";
        if (!getline(cin,cmd) || cmd == "0") break;
        if (cmd == "1" || cmd == "2" || cmd == "7") {
            if (cmd == "1" && !edit(m)) continue;
            if (cmd == "7") {
                cout << "1 空图  2 校园  3 通道  4 无路  5 同点  6 绕行\n地图编号 > ";
                string s;
                getline(cin,s);
                if (s.size()!=1 || s[0]<'1' || s[0]>'6' || !loadMap(s[0]-'1',m)) {
                    cout << "编号或地图文件有误，保留当前地图。\n";
                    continue;
                }
            }
            a = aStar(m);
            show(m,a);
        } else if (cmd == "3") {
            int length = bfs(m);
            if (length == -1) cout << "BFS 无法到达";
            else cout << "BFS 最短步数 " << length;
            cout << (checkPath(m,a) ? "    核对通过\n" : "    核对失败\n");
        } else if (cmd == "4") {
            show(m,a);
        } else if (cmd == "5") {
            if (ifstream("task.txt")) {
                cout << "已有存档，输入 1 覆盖，其他键取消 > ";
                string yes;
                getline(cin,yes);
                if (yes != "1") continue;
            }
            cout << (saveTask("task.txt",m,a) ? "地图和结果已保存到 task.txt\n" : "保存失败。\n");
        } else if (cmd == "6") {
            if (loadTask("task.txt",m,a)) {
                cout << "已读取 task.txt\n";
                show(m,a);
            } else cout << "存档缺失或内容错误，当前结果不变。\n";
        } else cout << "请输入 0 至 7 的菜单编号。\n";
    }
    return 0;
}
