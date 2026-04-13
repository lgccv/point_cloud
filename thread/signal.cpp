#include<vector>
#include <iostream>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <glog/logging.h>

typedef void (*sighandler_t)(int);
sighandler_t oldact;

void handle(int sig){
    LOG(INFO) << "i catch the single";
    signal(SIGINT,oldact);
}

int main()
{
    oldact = signal(SIGINT,handle);
    while(1)
    {
        sleep(1);
    }
    return 0;
}