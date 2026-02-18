#include <cmath>
#include <iostream>
#include <fstream>
#include <sstream>
#include <map>
#include <string>
#include <vector>
#include <stdexcept>
#include <limits>
#include <algorithm>
#include <thread>  // 保留，预留多线程扩展

/* 本程序模拟C919的襟缝翼控制逻辑：
   1. 襟翼自动收回功能（基于速度减载）
   2. 襟翼减载功能（超速自动收回）
   3. 缝翼低速/大迎角锁定功能（防止缝翼收回）
   4. 襟/缝翼巡航锁定功能（高高度禁止放出）
*/

// -------------------- 常量定义 --------------------
const float CRUISE_ALTITUDE       = 20000.0f;   // 巡航高度阈值（英尺）
const float SLAT_LOCK_AOA         = 8.0f;        // 缝翼锁定迎角阈值（度）
const float SLAT_LOCK_IAS         = 180.0f;      // 缝翼锁定速度阈值（节）
const float FLAP_1F_THRESHOLD     = 200.0f;      // 1+F 构型速度阈值（节）
const float FLAP_RETRACT_MARGIN   = 10.0f;       // 减载超速余量（节）

// -------------------- 数据结构 --------------------
struct SensorData {
    std::string leverDetent;      // 襟翼手柄位置：0,1,2,3,FULL
    float AGL;                    // 无线电高度（英尺）
    float IAS;                    // 指示空速（节）
    float AOA;                    // 迎角（度）
    int heading;                  // 磁航向（度）
    float MSL;                    // 海拔高度（英尺）

    // 从一行CSV数据解析
    bool fromCSV(const std::string& line) {
        std::istringstream ss(line);
        std::string token;
        try {
            std::getline(ss, leverDetent, ',');
            std::getline(ss, token, ','); AGL = std::stof(token);
            std::getline(ss, token, ','); IAS = std::stof(token);
            std::getline(ss, token, ','); AOA = std::stof(token);
            std::getline(ss, token, ','); heading = std::stoi(token);
            std::getline(ss, token, ','); MSL = std::stof(token);
        } catch (...) {
            return false;
        }
        return true;
    }
};

class AircraftStatus {
public:
    std::string leverDetent;      // 手柄指令
    std::string flapConfig;       // 实际襟/缝翼构型：0,1,1+F,2,3,4
    int flapDegrees;              // 襟翼角度（度）
    int slatDegrees;              // 缝翼角度（度）
    int heading;                  // 磁航向（度）
    float AOA;                    // 迎角（度）
    float MSL;                    // 海拔高度（英尺）
    float AGL;                    // 无线电高度（英尺）
    float IAS;                    // 指示空速（节）

    AircraftStatus()
        : leverDetent("0"), flapConfig("0"), flapDegrees(0), slatDegrees(0),
          heading(0), AOA(0.0f), MSL(0.0f), AGL(0.0f), IAS(0.0f) {}

    AircraftStatus(const std::string& ld, const std::string& fc, int fd, int sd,
                   float agl, float ias, float aoa, int hdg, float msl)
        : leverDetent(ld), flapConfig(fc), flapDegrees(fd), slatDegrees(sd),
          AGL(agl), IAS(ias), AOA(aoa), heading(hdg), MSL(msl) {
        // 输入验证
        if (heading < 0 || heading > 359)
            throw std::invalid_argument("Heading must be 0-359");
        if (MSL < 0 || MSL > 50000)
            throw std::invalid_argument("MSL must be 0-50000 ft");
        if (AGL < 0 || AGL > 50000)
            throw std::invalid_argument("AGL must be 0-50000 ft");
        if (IAS < 0 || IAS > 1000)
            throw std::invalid_argument("IAS must be 0-1000 kt");
        if (AOA < -10 || AOA > 30)
            throw std::invalid_argument("AOA must be -10 to 30 deg");
    }

    // 更新飞行参数（传感器数据）
    void updateFlightParams(const SensorData& sd) {
        leverDetent = sd.leverDetent;
        AGL = sd.AGL;
        IAS = sd.IAS;
        AOA = sd.AOA;
        heading = sd.heading;
        MSL = sd.MSL;
    }

    // 根据构型设置角度
    void setAnglesFromConfig() {
        static const std::map<std::string, int> flapMap = {
            {"0", 0}, {"1", 0}, {"1+F", 10}, {"2", 19}, {"3", 25}, {"4", 34}
        };
        static const std::map<std::string, float> slatMap = {
            {"0", 0}, {"1", 21}, {"1+F", 21}, {"2", 21}, {"3", 21}, {"4", 26.5f}
        };
        auto fit = flapMap.find(flapConfig);
        auto sit = slatMap.find(flapConfig);
        if (fit != flapMap.end() && sit != slatMap.end()) {
            flapDegrees = fit->second;
            slatDegrees = static_cast<int>(sit->second); // 缝翼角度取整，实际可用float
        } else {
            throw std::runtime_error("Invalid flap configuration: " + flapConfig);
        }
    }

    // 打印当前状态
    void print() const {
        std::cout << "Lever:" << leverDetent
                  << " Config:" << flapConfig
                  << " Flap:" << flapDegrees
                  << " Slat:" << slatDegrees
                  << " AGL:" << AGL
                  << " IAS:" << IAS
                  << " AOA:" << AOA
                  << " MSL:" << MSL << std::endl;
    }
};

// -------------------- 襟缝翼逻辑映射表 --------------------
// 手柄位置到基本构型的映射
std::map<std::string, std::string> leverToBaseConfig = {
    {"0", "0"}, {"1", "1"}, {"2", "2"}, {"3", "3"}, {"FULL", "4"}
};

// 构型顺序（用于比较大小）
std::map<std::string, int> configOrder = {
    {"0", 0}, {"1", 1}, {"1+F", 2}, {"2", 3}, {"3", 4}, {"4", 5}
};

// 标牌速度（节），无穷大表示无限速
std::map<std::string, float> placardSpeed = {
    {"0", std::numeric_limits<float>::infinity()},
    {"1", 230.0f},
    {"1+F", 215.0f},
    {"2", 200.0f},
    {"3", 185.0f},
    {"4", 177.0f}
};

// 返回前一个构型（按顺序）
std::string prevConfig(const std::string& cfg) {
    static const std::vector<std::string> order = {"0","1","1+F","2","3","4"};
    auto it = std::find(order.begin(), order.end(), cfg);
    if (it == order.begin() || it == order.end()) return cfg; // 已经是第一个或无效
    return *(it - 1);
}

// 比较两个构型大小（cfg1 >= cfg2 ?）
bool configGreaterOrEqual(const std::string& cfg1, const std::string& cfg2) {
    return configOrder.at(cfg1) >= configOrder.at(cfg2);
}

// -------------------- 核心逻辑函数 --------------------
// 根据当前状态和传感器数据计算新的襟缝翼构型
std::string computeNewConfig(const AircraftStatus& current, const SensorData& sensor) {
    // 1. 手柄指令 -> 基本目标构型
    std::string base = leverToBaseConfig.at(sensor.leverDetent);

    // 2. 巡航锁定：高于巡航高度强制为0
    if (sensor.MSL > CRUISE_ALTITUDE) {
        base = "0";
    }

    // 3. 缝翼锁定下限：若当前缝翼已放出且满足锁定条件，则不能低于"1"
    std::string lowerBound = "0";
    if (configGreaterOrEqual(current.flapConfig, "1") &&
        (sensor.AOA > SLAT_LOCK_AOA || sensor.IAS < SLAT_LOCK_IAS)) {
        lowerBound = "1";
    }

    // 4. 取最大值（按顺序）
    std::string target = (configGreaterOrEqual(base, lowerBound) ? base : lowerBound);

    // 5. 如果目标为"1"，根据速度决定是"1"还是"1+F"
    if (target == "1") {
        if (sensor.IAS < FLAP_1F_THRESHOLD) {
            target = "1+F";
        }
    }

    // 6. 襟翼减载：超速时自动收回（直到满足标牌速度或下限）
    while (sensor.IAS > placardSpeed[target] + FLAP_RETRACT_MARGIN &&
           configGreaterOrEqual(target, lowerBound) && target != lowerBound) {
        std::string prev = prevConfig(target);
        if (configGreaterOrEqual(prev, lowerBound)) {
            target = prev;
        } else {
            break; // 无法继续降低
        }
    }

    // 最终返回目标构型
    return target;
}

// -------------------- 数据读取函数 --------------------
std::vector<SensorData> loadSensorData(const std::string& filename) {
    std::vector<SensorData> data;
    std::ifstream file(filename);
    if (!file.is_open()) {
        throw std::runtime_error("Cannot open file: " + filename);
    }

    std::string line;
    int lineNum = 0;
    while (std::getline(file, line)) {
        ++lineNum;
        // 跳过空行和注释（可选）
        if (line.empty() || line[0] == '#') continue;

        SensorData sd;
        if (!sd.fromCSV(line)) {
            std::cerr << "Warning: Failed to parse line " << lineNum << std::endl;
            continue;
        }
        data.push_back(sd);
    }
    return data;
}

// -------------------- 主程序 --------------------
int main() {
    try {
        // 初始化飞机状态（假设在地面，构型0）
        AircraftStatus aircraft;

        // 加载传感器数据（CSV文件每行：lever,AGL,IAS,AOA,heading,MSL）
        std::string filename = "flight_data.csv";
        std::vector<SensorData> sensorData = loadSensorData(filename);

        if (sensorData.empty()) {
            std::cerr << "No valid sensor data found." << std::endl;
            return 1;
        }

        // 模拟循环
        int step = 0;
        for (const auto& sd : sensorData) {
            std::cout << "\n--- Step " << ++step << " ---" << std::endl;

            // 更新飞行参数
            aircraft.updateFlightParams(sd);

            // 计算新构型
            std::string newConfig = computeNewConfig(aircraft, sd);

            // 应用新构型
            aircraft.flapConfig = newConfig;
            aircraft.setAnglesFromConfig();

            // 输出当前状态
            aircraft.print();
        }

        std::cout << "\nSimulation completed successfully." << std::endl;
        return 0;
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}