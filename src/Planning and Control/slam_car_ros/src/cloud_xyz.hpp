#pragma once

#include "slamcar/navigation.hpp"

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

namespace slam_car_ros {

// 根据 PointCloud2 的字段和行步长读 XYZ，支持按行填充以及两种字节序。
class CloudXYZ {
public:
    explicit CloudXYZ(const sensor_msgs::msg::PointCloud2& cloud)
        : x_(axis(cloud, "x")), y_(axis(cloud, "y")), z_(axis(cloud, "z")) {
        const std::uint16_t one = 1;
        const bool host_big_endian = *reinterpret_cast<const unsigned char*>(&one) == 0;
        swap_bytes_ = cloud.is_bigendian != host_big_endian;
        if (std::uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
            std::uint64_t(cloud.height) * cloud.row_step > cloud.data.size()) {
            throw std::invalid_argument("PointCloud2 data is shorter than its dimensions");
        }
    }

    slamcar::Point3 point(const std::uint8_t* base) const {
        return {coordinate(base, x_), coordinate(base, y_), coordinate(base, z_)};
    }

private:
    struct Axis { std::size_t offset; bool is_double; };

    static Axis axis(const sensor_msgs::msg::PointCloud2& cloud, const std::string& name) {
        using Field = sensor_msgs::msg::PointField;
        for (const auto& field : cloud.fields) {
            if (field.name != name) continue;
            const bool is_double = field.datatype == Field::FLOAT64;
            const auto size = is_double ? sizeof(double) : sizeof(float);
            if ((is_double || field.datatype == Field::FLOAT32) && field.count >= 1 &&
                std::uint64_t(field.offset) + size <= cloud.point_step) {
                return {field.offset, is_double};
            }
            break;
        }
        throw std::invalid_argument("Missing or invalid PointCloud2 field: " + name);
    }

    template<class T>
    T read(const std::uint8_t* input) const {
        T value;
        if (swap_bytes_) {
            std::array<std::uint8_t, sizeof(T)> bytes;
            std::reverse_copy(input, input + sizeof(T), bytes.begin());
            std::memcpy(&value, bytes.data(), sizeof(T));
        } else {
            std::memcpy(&value, input, sizeof(T));
        }
        return value;
    }

    double coordinate(const std::uint8_t* base, Axis axis) const {
        return axis.is_double ? read<double>(base + axis.offset) : read<float>(base + axis.offset);
    }

    Axis x_, y_, z_;
    bool swap_bytes_{};
};

}  // namespace slam_car_ros
