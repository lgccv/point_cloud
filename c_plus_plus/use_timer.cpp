#include <glog/logging.h>
#include <chrono>
#include <thread>

class TimerModule
{
 public:
    void run();

    /* sleep hangs when roll system time back */
    void onStopTimer();
    void startTimer();

 private:
    uint64_t timer_1s_counter_;

    bool stop_timer_;
    std::thread timer_thread_;
};

void TimerModule::startTimer() {
    // 下面添加了50ms延时，以保证state_已切换为RUNNING
    std::this_thread::sleep_for(std::chrono::milliseconds(50));  // 50ms

    while(60) 
    {

        std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 50ms
        LOG(INFO) << "sleep for 100 ms";
        
    }

    LOG(INFO) << "Timer thread exit!";
}



int main()
{
    TimerModule timer;
    timer.startTimer();

    return 0;
}