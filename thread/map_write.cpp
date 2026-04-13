// 共享内存:主要带来效率提升
#include <stdio.h>
#include <unistd.h>
#include <sys/mman.h>
#include <stdlib.h>
#include <string.h>

#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <glog/logging.h>

int main()
{
    int fd;
    // 注意：文本中要预留字节
    fd = open("/home/standard/code/pcl/thread/test.txt",O_RDWR);
    if (fd <0)
    {
        LOG(INFO) << "open fail";
        return 0;
    }

    LOG(INFO) << "fd:" << fd;

    void *addr; // 文件映射的地址
    addr = mmap(NULL,1000,PROT_READ|PROT_WRITE,MAP_SHARED,fd,0);
    if (addr == MAP_FAILED)
    {
        LOG(INFO) << "map fail";
        return 0;
    }

    LOG(INFO) << "addr:" << addr ;

    // 往内存写数据
    int i=0;
    while(i<100)
    {
        memcpy((addr+i),"a",1);
        i = i+1;
        usleep(1000000);
    }

    // 往内存读数据
    //LOG(INFO) << "text:" << (char*)addr;
    return 0;
}