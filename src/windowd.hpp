#ifndef _WINDOWD_HPP_
#define _WINDOWD_HPP_

#include <deque>
#include <unordered_map>

class CircularQueueD {
private:
    std::deque<int> myQueue;  // 记录每周期是否有发包
    std::deque<int> destQueue; // 记录每周期的目的地
    std::unordered_map<int, int> destCount; // 记录当前窗口内各个目的地的累计数量
    int maxSize;  // 窗口最大大小
    int size;  // 当前窗口大小
    int maxCount; // 当前窗口内相同目的地的最大包数

    // Enqueue operation with value
    void enqueue(int value, int dest) {
        if (size < maxSize) {
            myQueue.push_back(value);
            destQueue.push_back(dest);
            size++;
        } else {
            // 窗口已满，移除最早的数据
            if (myQueue.front() == 1) { // 只有当之前的周期确实发送了数据才更新 destCount
                int oldDest = destQueue.front();
                if (--destCount[oldDest] == 0) {
                    destCount.erase(oldDest); // 若该目的地计数归零，则移除
                }
            }
            myQueue.pop_front();
            destQueue.pop_front();
            
            myQueue.push_back(value);
            destQueue.push_back(dest);
        }

        // 记录新目的地的计数，并更新 maxCount
        if (value == 1) {
            destCount[dest]++;
            maxCount = std::max(maxCount, destCount[dest]);
        }
    }

public:
    CircularQueueD(int maxsize) : maxSize(maxsize), size(0), maxCount(0) {}

    // 记录当前周期向某个目的地 `dest` 发送了数据包
    void addFlit(int dest) {
        enqueue(1, dest);
    }

    // 记录当前周期未发送数据包，目的地设为 `-1`（无效值）
    void addNoFlit() {
        enqueue(0, -1);
    }

    // 返回窗口内相同目的地的最大包数比例
    float getMaxFlitsPerDest() const {
        return maxCount / 100.0;
    }

    // 打印当前窗口内目的地统计信息
    void printQueue() const {
        *gWatchOut << "Queue elements: ";
        for (auto num : myQueue) {
            *gWatchOut << num << " ";
        }
        *gWatchOut << "\nDestination counts: ";
        for (const auto& entry : destCount) {
            *gWatchOut << "[Dest " << entry.first << ": " << entry.second << "] ";
        }
        *gWatchOut << std::endl;
    }
};

#endif