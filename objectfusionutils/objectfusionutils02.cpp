#include "objectfusionutils.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <logger/logger.hpp>

CalculateAllCorners::CalculateAllCorners()
{
    LOG_INFO("Calculating missing corner points for irregular trucks!!!");
    box_size_.resize(5);
}

CalculateAllCorners::~CalculateAllCorners()
{
    box_size_.clear();
}

bool CalculateAllCorners::setInputCorners(std::vector<int> id, std::vector<cv::Point3f> data)
{
    if (id.empty())
    {
        LOG_WARN("check input corners size ! ! !");
        return false;
    }
    corners_id_ = std::move(id);
    corners_data_ = std::move(data);
    isSetInputCorners_ = true;
    return true;
}

void CalculateAllCorners::setBoxSize(float l1, float l2, float h1, float h2, float w)
{
    const float eps = 1e-6f;
    box_size_[0] = (l1 == 0.0f) ? eps : l1;
    box_size_[1] = (l2 == 0.0f) ? eps : l2;
    box_size_[2] = (h1 == 0.0f) ? eps : h1;
    box_size_[3] = (h2 == 0.0f) ? eps : h2;
    box_size_[4] = (w == 0.0f) ? eps : w;
    isSetBoxSize_ = true;
}

bool CalculateAllCorners::is_ascending(const std::vector<int>& id_vector)
{
    const size_t sz = id_vector.size();
    if (!(sz >= TOTAL_CORNERS - 5 && sz <= TOTAL_CORNERS - 1))
    {
        LOG_WARN("corner size should be : {} or {}, please check!!!", TOTAL_CORNERS - 2, TOTAL_CORNERS - 1);
        return false;
    }
    for (size_t i = 0; i < sz - 1; ++i)
    {
        if (id_vector[i] >= id_vector[i + 1])
        {
            LOG_WARN("corners should be ascending, please check!!!");
            return false;
        }
    }
    return true;
}

bool CalculateAllCorners::checkMissingCorner(std::vector<int> corners, std::vector<int>& missing)
{
    if (!is_ascending(corners))
        return false;

    std::vector<bool> present(TOTAL_CORNERS, false);
    for (int id : corners)
    {
        if (id % 10 == 0 && id / 10 >= 0 && id / 10 < TOTAL_CORNERS)
            present[id / 10] = true;
    }

    for (int i = 0; i < TOTAL_CORNERS; ++i)
    {
        if (!present[i])
        {
            missing.push_back(i * 10);
        }
    }
    return true;
}
/**
 * 功能：根据方向向量计算点P2
 * 原理：以B到A方向作为单位向量，从P1出发沿该方向移动长度l得到点P2
 */
void CalculateAllCorners::getDirectionVector(cv::Point3f A, cv::Point3f B,
                                             cv::Point3f P1, cv::Point3f& P2,
                                             float l)
{
    float vx = A.x - B.x;
    float vy = A.y - B.y;
    float vz = A.z - B.z;
    float norm = 1.0/std::sqrt(vx * vx + vy * vy + vz * vz);
    P2.x = P1.x + vx * norm * l;
    P2.y = P1.y + vy * norm * l;
    P2.z = P1.z + vz * norm * l;
}
/**
 * 功能：在平面ABC上，AB、AC分别为x、y轴，根据右手定则，先沿法向量方向从P1移动h得到临时点temp，再沿BA方向从temp移动l得到P2 * 
 */
void CalculateAllCorners::getPlaneVector(cv::Point3f A, cv::Point3f B, cv::Point3f C,
                                         cv::Point3f P1, cv::Point3f& P2,
                                         float h, float l)
{
    cv::Point3f u(B.x - A.x, B.y - A.y, B.z - A.z);
    cv::Point3f v(C.x - A.x, C.y - A.y, C.z - A.z);
    float nx = u.y * v.z - u.z * v.y;
    float ny = u.z * v.x - u.x * v.z;
    float nz = u.x * v.y - u.y * v.x;
    float norm = 1.0/std::sqrt(nx * nx + ny * ny + nz * nz);

    cv::Point3f temp;
    temp.x = P1.x + nx * norm * h;
    temp.y = P1.y + ny * norm * h;
    temp.z = P1.z + nz * norm * h;

    getDirectionVector(A, B, temp, P2, l);
}

std::vector<cv::Point3f> CalculateAllCorners::calculate1(const std::vector<int> missing)
{
    std::vector<cv::Point3f> missing_corners;
    if (!isSetInputCorners_ || !isSetBoxSize_ || missing.size() != 1)
    {
        LOG_WARN("calculate1 input invalid ! ! !");
        return missing_corners;
    }
    auto start_time = std::chrono::high_resolution_clock::now();
    int miss_id = missing[0];

    cv::Point3f P;
    switch (miss_id)
    {
    case 0: //left back top corner
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[2], P, box_size_[4]);
        break;
    case 10: //left front top corner
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[1], P, box_size_[4]);
        break;
    case 20: //right front top corner
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[1], P, box_size_[4]);
        break;
    case 30: //right back top corner
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[0], P, box_size_[4]);
        break;
    case 40: //right back bottom corner
        getDirectionVector(corners_data_[3], corners_data_[0], corners_data_[4], P, box_size_[4]);
        break;
    case 50: //left back bottom corner
        getDirectionVector(corners_data_[0], corners_data_[3], corners_data_[4], P, box_size_[4]);
        break;
    case 60: //left front bottom corner
        getDirectionVector(corners_data_[1], corners_data_[2], corners_data_[6], P, box_size_[4]);
        break;
    case 70: //right front bottom corner
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[6], P, box_size_[4]);
        break;
    default:
        LOG_WARN("calculate1 unsupported missing id: {}", miss_id);
        return missing_corners;
    }
    auto end_time = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> duration = end_time - start_time;
    LOG_INFO("[Miss One] Total cost time: {} ms", duration.count());
    missing_corners.push_back(P);
    return missing_corners;
}

std::vector<cv::Point3f> CalculateAllCorners::calculate2(const std::vector<int> missing)
{
    std::vector<cv::Point3f> missing_corners;
    auto start_time = std::chrono::high_resolution_clock::now();
    auto has_miss = [&](int id) { return std::find(missing.begin(), missing.end(), id) != missing.end(); };
    if (has_miss(0) && has_miss(10))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[3], corners_data_[2], corners_data_[1], P0, box_size_[4]);
        missing_corners.push_back(P0);

        cv::Point3f P1;
        getDirectionVector(corners_data_[3], corners_data_[2], corners_data_[0], P1, box_size_[4]);
        missing_corners.push_back(P1);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z, missing[1], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(50))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[2], P0, box_size_[4]);
        missing_corners.push_back(P0);
        cv::Point3f P5;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[3], P5, box_size_[4]);
        missing_corners.push_back(P5);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z, missing[1], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(10) && has_miss(20))
    {
        cv::Point3f P1;
        getDirectionVector(corners_data_[0], corners_data_[3], corners_data_[4], P1, box_size_[2]);
        missing_corners.push_back(P1);
        cv::Point3f P2;
        getDirectionVector(corners_data_[1], corners_data_[2], corners_data_[5], P2, box_size_[2]);
        missing_corners.push_back(P2);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P1.x, P1.y, P1.z, missing[1], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Two] time: {}", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(30))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[2], corners_data_[3], corners_data_[1], P2, box_size_[4]);
        missing_corners.push_back(P2);

        cv::Point3f P3;
        getDirectionVector(corners_data_[2], corners_data_[3], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z, missing[1], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(30) && has_miss(40))
    {
        cv::Point3f P3;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);

        cv::Point3f P4;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[3], P4, box_size_[4]);
        missing_corners.push_back(P4);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P3.x, P3.y, P3.z, missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(40) && has_miss(50))
    {
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[3], P4, box_size_[3], box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[0], P5, box_size_[3], box_size_[1]);
        missing_corners.push_back(P5);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P4.x, P4.y, P4.z, missing[1], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(50) && has_miss(60))
    {
        cv::Point3f P5;
        getDirectionVector(corners_data_[1], corners_data_[2], corners_data_[4], P5, box_size_[4]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getDirectionVector(corners_data_[1], corners_data_[2], corners_data_[5], P6, box_size_[4]);
        missing_corners.push_back(P6);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P5.x, P5.y, P5.z, missing[1], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(60) && has_miss(70))
    {
        cv::Point3f P6;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[3], corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[3], corners_data_[2], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P6.x, P6.y, P6.z, missing[1], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(40) && has_miss(70))
    {
        cv::Point3f P4;
        getDirectionVector(corners_data_[3], corners_data_[0], corners_data_[4], P4, box_size_[4]);
        missing_corners.push_back(P4);
        cv::Point3f P7;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[5], P7, box_size_[4]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P4.x, P4.y, P4.z, missing[1], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(50) && has_miss(70))
    {
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[0], P5, box_size_[3], box_size_[1]);
        missing_corners.push_back(P5);
        cv::Point3f P7;
        getDirectionVector(corners_data_[1], corners_data_[5], corners_data_[2], P7, box_size_[2]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P5.x, P5.y, P5.z, missing[1], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(40) && has_miss(60))
    {
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[3], P4, box_size_[3], box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P6;
        getDirectionVector(corners_data_[1], corners_data_[6], corners_data_[1], P6, box_size_[2]);
        missing_corners.push_back(P6);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Two] corner {}: [{}, {}, {}] and corner {}: [{}, {}, {}]", missing[0], P4.x, P4.y, P4.z, missing[1], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Two] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
}

std::vector<cv::Point3f> CalculateAllCorners::calculate3(const std::vector<int> missing)
{
    std::vector<cv::Point3f> missing_corners;
    auto start_time = std::chrono::high_resolution_clock::now();
    auto has_miss = [&](int id) { return std::find(missing.begin(), missing.end(), id) != missing.end(); };
    if (has_miss(20) && has_miss(30) && has_miss(40))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[4], corners_data_[3], corners_data_[1], P2, box_size_[4]);
        missing_corners.push_back(P2);

        cv::Point3f P3;
        getDirectionVector(corners_data_[4], corners_data_[3], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);

        cv::Point3f P4;
        getDirectionVector(corners_data_[4], corners_data_[0], corners_data_[2], P4, box_size_[4]);
        missing_corners.push_back(P4);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(30) && has_miss(70))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[2], corners_data_[3], corners_data_[1], P2, box_size_[4]);
        missing_corners.push_back(P2);

        cv::Point3f P3;
        getDirectionVector(corners_data_[2], corners_data_[3], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);

        cv::Point3f P7;
        getDirectionVector(corners_data_[2], corners_data_[3], corners_data_[4], P7, box_size_[4]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(40) && has_miss(70))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[1], P2, box_size_[4]);
        missing_corners.push_back(P2);

        cv::Point3f P4;
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[3], P4, box_size_[4]);
        missing_corners.push_back(P4);

        cv::Point3f P7;
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[4], P7, box_size_[4]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(30) && has_miss(40) && has_miss(70))
    {
        cv::Point3f P3;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);
        cv::Point3f P4;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[3], P4, box_size_[4]);
        missing_corners.push_back(P4);
        cv::Point3f P7;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[4], P7, box_size_[4]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(30) && has_miss(40) && has_miss(50))
    {
        cv::Point3f P3;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[0], P4, box_size_[3], box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P5, box_size_[3], box_size_[1] + box_size_[0]);
        missing_corners.push_back(P5);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(10) && has_miss(50))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[3], corners_data_[4], corners_data_[1], P0, box_size_[4]);
        missing_corners.push_back(P0);
        cv::Point3f P1;
        getDirectionVector(corners_data_[3], corners_data_[4], corners_data_[0], P1, box_size_[4]);
        missing_corners.push_back(P1);
        cv::Point3f P5;
        getDirectionVector(corners_data_[3], corners_data_[4], corners_data_[2], P5, box_size_[4]);
        missing_corners.push_back(P5);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(40) && has_miss(50))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[2], P0, box_size_[4]);
        missing_corners.push_back(P0);
        cv::Point3f P4;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[2], P4, box_size_[3], -box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[0], P5, box_size_[3], -box_size_[1] - box_size_[0]);
        missing_corners.push_back(P5);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(10) && has_miss(60))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[3], corners_data_[2], corners_data_[1], P0, box_size_[4]);
        missing_corners.push_back(P0);
        cv::Point3f P1;
        getDirectionVector(corners_data_[3], corners_data_[2], corners_data_[0], P1, box_size_[4]);
        missing_corners.push_back(P1);
        cv::Point3f P6;
        getDirectionVector(corners_data_[3], corners_data_[2], corners_data_[5], P6, box_size_[4]);
        missing_corners.push_back(P6);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(50) && has_miss(60))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[2], P0, box_size_[4]);
        missing_corners.push_back(P0);
        cv::Point3f P5;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[3], P5, box_size_[4]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[4], P6, box_size_[4]);
        missing_corners.push_back(P6);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(10) && has_miss(50) && has_miss(60))
    {
        cv::Point3f P1;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[1], P1, box_size_[4]);
        missing_corners.push_back(P1);
        cv::Point3f P5;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[3], P5, box_size_[4]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[4], P6, box_size_[4]);
        missing_corners.push_back(P6);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners; 
    }
    if (has_miss(20) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[1], corners_data_[0], corners_data_[2], P2, box_size_[0]);
        missing_corners.push_back(P2);
        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[2], corners_data_[0], corners_data_[1], corners_data_[1], P7, box_size_[2], box_size_[4]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(10) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P1;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[1], P1, box_size_[4]);
        missing_corners.push_back(P1);
        cv::Point3f P6;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[0], P6, box_size_[2], box_size_[0]);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[0], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[1], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Three] corner {}: [{}, {}, {}]", missing[2], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Three] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
}

std::vector<cv::Point3f> CalculateAllCorners::calculate4(const std::vector<int> missing)
{
    std::vector<cv::Point3f> missing_corners;
    auto start_time = std::chrono::high_resolution_clock::now();
    auto has_miss = [&](int id) { return std::find(missing.begin(), missing.end(), id) != missing.end(); };
    if (has_miss(20) && has_miss(30) && has_miss(40) && has_miss(70))
    {
        cv::Point3f P2;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[1], P2, box_size_[4], 1e-6f);
        missing_corners.push_back(P2);

        cv::Point3f P3;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4], 1e-6f);
        missing_corners.push_back(P3);

        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[2], P4, box_size_[4], 1e-6f);
        missing_corners.push_back(P4);

        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[3], P7, box_size_[4], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[1], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[2], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[3], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Four] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(10) && has_miss(50) && has_miss(60))
    {
        cv::Point3f P0;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], P0, box_size_[4], 1e-6f);
        missing_corners.push_back(P0);

        cv::Point3f P1;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], P1, box_size_[4], 1e-6f);
        missing_corners.push_back(P1);

        cv::Point3f P5;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], P5, box_size_[4], 1e-6f);
        missing_corners.push_back(P5);

        cv::Point3f P6;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], P6, box_size_[4], 1e-6f);
        missing_corners.push_back(P6);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[1], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Four] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(40) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        /*exit 00 10 20 30*/
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[3], P4, box_size_[3], box_size_[1]);
        missing_corners.push_back(P4);

        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[0], P5, box_size_[3], box_size_[1]);
        missing_corners.push_back(P5);

        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);

        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[2], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[0], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[1], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[2], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[3], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Four] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(40) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[1], P2, box_size_[4]);
        missing_corners.push_back(P2);

        cv::Point3f P4;
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[3], P4, box_size_[4]);
        missing_corners.push_back(P4);

        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);

        cv::Point3f P7;
        getPlaneVector(corners_data_[2], corners_data_[0], corners_data_[1], corners_data_[1], P7, box_size_[1], box_size_[4]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[2], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[3], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Four] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(10) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P1;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[1], P1, box_size_[4]);
        missing_corners.push_back(P1);

        cv::Point3f P5;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[3], P5, box_size_[4]);
        missing_corners.push_back(P5);

        cv::Point3f P6;
        getPlaneVector(corners_data_[2], corners_data_[0], corners_data_[1], corners_data_[1], P6, box_size_[2], -box_size_[4]);
        missing_corners.push_back(P6);

        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[0], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[1], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[2], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Four] corner {}: [{}, {}, {}]", missing[3], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Four] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
}



std::vector<cv::Point3f> CalculateAllCorners::calculate5(const std::vector<int> missing)
{
    std::vector<cv::Point3f> missing_corners;
    auto start_time = std::chrono::high_resolution_clock::now();
    auto has_miss = [&](int id) { return std::find(missing.begin(), missing.end(), id) != missing.end(); };
    if (has_miss(30) && has_miss(40) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P3;
        getDirectionVector(corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4]);
        missing_corners.push_back(P3);
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[2], P4, box_size_[3], box_size_[1] + box_size_[0]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[0], P5, box_size_[3], box_size_[1]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[2], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(40) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P2;
        getDirectionVector(corners_data_[2], corners_data_[0], corners_data_[1], P2, box_size_[4]);
        missing_corners.push_back(P2);
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[2], P4, box_size_[3], box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[0], P5, box_size_[3], box_size_[1]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], corners_data_[2], corners_data_[2], P7, box_size_[2], box_size_[0]);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(40) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P0;
        getDirectionVector(corners_data_[0], corners_data_[1], corners_data_[2], P0, box_size_[4]);
        missing_corners.push_back(P0);
        cv::Point3f P4;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[2], P4, box_size_[3], -box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[0], P5, box_size_[3], -box_size_[1] - box_size_[0]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[0], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[1], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(10) && has_miss(40) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P1;
        getDirectionVector(corners_data_[0], corners_data_[2], corners_data_[1], P1, box_size_[4]);
        missing_corners.push_back(P1);
        cv::Point3f P4;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[2], P4, box_size_[3], -box_size_[1]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[0], P5, box_size_[3], -box_size_[1]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[0], P6, box_size_[2], box_size_[0]);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[1], corners_data_[2], corners_data_[0], corners_data_[1], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(30) && has_miss(40) && has_miss(50) && has_miss(70))
    {
        cv::Point3f P2;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[1], P2, box_size_[4], 1e-6f);
        missing_corners.push_back(P2);
        cv::Point3f P3;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4], 1e-6f);
        missing_corners.push_back(P3);
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[1], P2, corners_data_[0], P4, box_size_[3], box_size_[1] + box_size_[0]);
        missing_corners.push_back(P4);
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], P2, corners_data_[1], P5, box_size_[3], box_size_[1] + box_size_[0]);
        missing_corners.push_back(P5);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[2], P7, box_size_[4], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(20) && has_miss(30) && has_miss(40) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P2;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[1], P2, box_size_[4], 1e-6f);
        missing_corners.push_back(P2);
        cv::Point3f P3;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[0], P3, box_size_[4], 1e-6f);
        missing_corners.push_back(P3);
        cv::Point3f P4;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[2], P4, box_size_[4], 1e-6f);
        missing_corners.push_back(P4);
        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], P2, corners_data_[1], P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], P2, P2, P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P2.x, P2.y, P2.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P3.x, P3.y, P3.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P4.x, P4.y, P4.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(10) && has_miss(40) && has_miss(50) && has_miss(60))
    {
        cv::Point3f P0;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[1], P0, box_size_[4], 1e-6f);
        missing_corners.push_back(P0);
        cv::Point3f P1;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[0], P1, box_size_[4], 1e-6f);
        missing_corners.push_back(P1);
        cv::Point3f P5;
        getPlaneVector(corners_data_[0], corners_data_[1], P0, corners_data_[1], P5, box_size_[3], -box_size_[1]);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], P5, P6, box_size_[4], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[2], corners_data_[1], corners_data_[2], P7, box_size_[4], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
    if (has_miss(0) && has_miss(10) && has_miss(50) && has_miss(60) && has_miss(70))
    {
        cv::Point3f P0;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], corners_data_[1], P0, box_size_[4], 1e-6f);
        missing_corners.push_back(P0);
        cv::Point3f P1;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], corners_data_[0], P1, box_size_[4], 1e-6f);
        missing_corners.push_back(P1);
        cv::Point3f P5;
        getPlaneVector(corners_data_[1], corners_data_[0], corners_data_[2], corners_data_[2], P5, box_size_[4], 1e-6f);
        missing_corners.push_back(P5);
        cv::Point3f P6;
        getPlaneVector(corners_data_[0], corners_data_[1], P0, P1, P6, box_size_[2], 1e-6f);
        missing_corners.push_back(P6);
        cv::Point3f P7;
        getPlaneVector(corners_data_[0], corners_data_[1], P0, corners_data_[0], P7, box_size_[2], 1e-6f);
        missing_corners.push_back(P7);
        auto end_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> duration = end_time - start_time;
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[0], P0.x, P0.y, P0.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[1], P1.x, P1.y, P1.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[2], P5.x, P5.y, P5.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[3], P6.x, P6.y, P6.z);
        LOG_INFO("[Miss Five] corner {}: [{}, {}, {}]", missing[4], P7.x, P7.y, P7.z);
        LOG_INFO("[Miss Five] Total cost time: {} ms", duration.count());
        return missing_corners;
    }
}
