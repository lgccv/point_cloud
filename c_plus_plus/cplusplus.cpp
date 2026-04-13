#include <iostream>
#include <memory>
#include <glog/logging.h>

class son
{
public:
    son()
    {
        LOG(INFO) << "new ok";

    }

public:
    void show()
    {
        LOG(INFO) << "show_result";
    }

};
int main()
{
    son* obi = new son();

    std::shared_ptr<son> share_obj= std::make_shared<son>();

    share_obj->show();

    return 0;
}