#ifndef OBJECTFUSIONUTILS_H
#define OBJECTFUSIONUTILS_H

#include <vector>
#include <logger/logger.hpp>
#include <opencv2/core/types.hpp>

class CalculateAllCorners
{
public:
    static constexpr int TOTAL_CORNERS = 8;

    CalculateAllCorners();
    ~CalculateAllCorners();

    bool setInputCorners(std::vector<int> id, std::vector<cv::Point3f> data);
    void setBoxSize(float l1, float l2, float h1, float h2, float w);

    bool is_ascending(const std::vector<int>& id_vector);
    bool checkMissingCorner(std::vector<int> corners, std::vector<int>& missing);

    void getDirectionVector(cv::Point3f A, cv::Point3f B,
                            cv::Point3f P1, cv::Point3f& P2,
                            float l);

    void getPlaneVector(cv::Point3f A, cv::Point3f B, cv::Point3f C,
                        cv::Point3f P1, cv::Point3f& P2,
                        float h, float l);
    // void getPlaneVector3D(cv::Point3f A, cv::Point3f B, cv::Point3f C,
    //                        cv::Point3f P1, cv::Point3f& P2,
    //                        float h, float l, float w);

    std::vector<cv::Point3f> calculate5(std::vector<int> missing);
    std::vector<cv::Point3f> calculate4(std::vector<int> missing);
    std::vector<cv::Point3f> calculate3(std::vector<int> missing);
    std::vector<cv::Point3f> calculate2(std::vector<int> missing);
    std::vector<cv::Point3f> calculate1(std::vector<int> missing);

private:
    static const float EPS = 1e-6f;
    std::vector<int> corners_id_;
    std::vector<cv::Point3f> corners_data_;
    std::vector<float> box_size_; // L1,L2,H1,H2,W
    bool isSetInputCorners_{false};
    bool isSetBoxSize_{false};
    int missingCornerID_{};
};

#endif // OBJECTFUSIONUTILS_H