#pragma once

// map_server 公共 ANSI 终端颜色，不依赖 ROS 或 PCL。
namespace map_server::color {

inline constexpr const char* RESET = "\033[0m";
inline constexpr const char* BLACK = "\033[30m";
inline constexpr const char* RED = "\033[31m";
inline constexpr const char* GREEN = "\033[32m";
inline constexpr const char* YELLOW = "\033[33m";
inline constexpr const char* BLUE = "\033[34m";
inline constexpr const char* MAGENTA = "\033[35m";
inline constexpr const char* CYAN = "\033[36m";
inline constexpr const char* WHITE = "\033[37m";
inline constexpr const char* REDPURPLE = "\033[95m";

inline constexpr const char* BOLDBLACK = "\033[1m\033[30m";
inline constexpr const char* BOLDRED = "\033[1m\033[31m";
inline constexpr const char* BOLDGREEN = "\033[1m\033[32m";
inline constexpr const char* BOLDYELLOW = "\033[1m\033[33m";
inline constexpr const char* BOLDBLUE = "\033[1m\033[34m";
inline constexpr const char* BOLDMAGENTA = "\033[1m\033[35m";
inline constexpr const char* BOLDCYAN = "\033[1m\033[36m";
inline constexpr const char* BOLDWHITE = "\033[1m\033[37m";
inline constexpr const char* BOLDREDPURPLE = "\033[1m\033[95m";

} // namespace map_server::color
