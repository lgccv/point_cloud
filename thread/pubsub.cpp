#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>
#include <functional>
#include <string>
#include <queue>
#include <mutex>
#include <condition_variable>

typedef std::shared_ptr<std::string> MsgPtr;

class SimplePubSub{
public:
    using Callback = std::function<void(const MsgPtr&)>;

    void subscribe(const Callback& cb)
    {
        callback_ = cb;
    }

    void publish(const MsgPtr& msg)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        msg_queue_.push(msg);
        cv_.notify_one();
    }

    void spin()
    {
        while (!stop_)
        {
            MsgPtr msg;
            {
                std::unique_lock<std::mutex> lk(mtx_);
                cv_.wait(lk,[&]{return !msg_queue_.empty() || stop_;}); // 这是什么意思？
                if (stop_) break;
                msg = msg_queue_.front();
                msg_queue_.pop();
            }
            if (callback_ && msg) callback_(msg);
        }
    }

    void stop(){
        stop_ = true;
        cv_.notify_all();
    }

private:
    Callback callback_;
    std::queue<MsgPtr> msg_queue_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::atomic<bool> stop_{false};
};

class HelloWorldModule{
public:
    HelloWorldModule(SimplePubSub& pubsub):pubsub_(pubsub){}

    void run(){
        pubsub_.subscribe([this](const MsgPtr& m){updateParaLoop(m);});
    }

    void updateParaLoop(const MsgPtr& m)
    {
        if (m && *m == "helloworld"){
            std::cout << "Received:" << *m <<std::endl;
        }
    }

private:
    SimplePubSub& pubsub_;
};


int main()
{
    SimplePubSub pubsub;
    HelloWorldModule module(pubsub);
    module.run();

    std::thread pub_thread([&pubsub]  //[&pubsub] 的作用是让 lambda 能够访问并操作外部的 pubsub 变量
    {
        for (int i=0;i<20;++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            pubsub.publish(std::make_shared<std::string>("helloworld"));
        }
        pubsub.stop();
    });

    pubsub.spin();
    pub_thread.join();
    return 0;
}