#ifndef __CPP_2D_SLAM__SHARED_MEM_H__
#define __CPP_2D_SLAM__SHARED_MEM_H__

#include <atomic>

// Painter가 화면에 표시하는 속도·방향 값. 예전에는 teleopt.hpp(POSIX termios, 헤더 안
// using namespace)에 함께 있어서, 쓰지 않는 텔레옵 코드가 core 라이브러리에 컴파일됐다.
class SharedMem{
private:
    std::atomic<double> speed_{0.0};
    std::atomic<double> theta_{0.0};
public:
    double get_theta() const { return theta_.load(); }
    double get_speed() const { return speed_.load(); }
    void set_theta(double t) { theta_.store(t); }
    void set_speed(double s) { speed_.store(s); }
};

#endif // __CPP_2D_SLAM__SHARED_MEM_H__
