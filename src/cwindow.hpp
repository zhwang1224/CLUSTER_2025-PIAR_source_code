#ifndef _CWINDOW_HPP_
#define _CWINDOW_HPP_

#include <deque>

class CWINDOW {
private:
    std::deque<int> PortQueue; // Queue, implemented using deque
    int maxSize;             // Maximum size of the queue
    int size;                // Current size of the queue
    int cycle;              // cycle count

public:
    CWINDOW(int maxsize) : maxSize(maxsize), size(0), cycle(-1) {
    }

    // Add 1 to the history window if a flit was sent in a cycle
    void enqueue_1(int value) {
        if(value == cycle){
            PortQueue[size-1] ++;
        }else{
            if (size < maxSize) {
                PortQueue.push_back(1);
                size++;
            } else {
                PortQueue.pop_front();
                PortQueue.push_back(1);
            }
        }
        cycle = value;
    }

    void enqueue_0(int value) {
        if(value == cycle){
            //PortQueue[size-1] ++;
        }else{
            if (size < maxSize) {
                PortQueue.push_back(0);
                size++;
            } else {
                PortQueue.pop_front();
                PortQueue.push_back(0);
            }
        }
        cycle = value;
    }

    void enqueue_oc(int value) {
        if (size < maxSize) {
            PortQueue.push_back(value);
            size++;
        } else {
            PortQueue.pop_front();
            PortQueue.push_back(value);
        }
    }

    // Method to get the sum of elements in PortQueue
    int sum() const {
        int sum = 0;
        for(int val : PortQueue) {
            sum += val;
        }
        return sum;
    }

    // Method to get the sum of the last 10 cycles or scaled sum if less than 10
    int sumLast10Cycles() const {
        int sum = 0;
        int count = 0;
        
        // Iterate from the end of the deque towards the beginning
        for(auto it = PortQueue.rbegin(); it != PortQueue.rend() && count < 10; ++it, ++count) {
            sum += *it;
        }
        
        return sum;
    }

    int sumLast20Cycles() const {
        int sum = 0;
        int count = 0;
        
        // Iterate from the end of the deque towards the beginning
        for(auto it = PortQueue.rbegin(); it != PortQueue.rend() && count < 20; ++it, ++count) {
            sum += *it;
        }
        
        return sum;
    }
    
    int calculate10CyclesQueue() const {
        if (size >= 11) {
            int lastElement = PortQueue.back();
            int eleventhLastElement = PortQueue[PortQueue.size() - 11];
            int difference = lastElement - eleventhLastElement;

            return difference;
            
        } else {
            if (size > 1) {
                int lastElement = PortQueue.back();
                int firstElement = PortQueue.front();
                int difference = lastElement - firstElement;

                return difference;
            } else {
                return 0; // Handle the case where the queue is empty
            }

        }
    }

    int calculate100CyclesQueue() const {
        if (size >= 11) {
            int lastElement = PortQueue.back();
            int eleventhLastElement = PortQueue[PortQueue.size() - 11];
            int difference = lastElement - eleventhLastElement;

            return difference * 10;
        } else {
            if (size > 1) {
                int lastElement = PortQueue.back();
                int firstElement = PortQueue.front();
                int difference = lastElement - firstElement;

                // Calculate the scaled difference
                int scaledDifference = (difference / (size-1)) * 10;

                return scaledDifference * 10;
            } else {
                return 0; // Handle the case where the queue is empty
            }
        }
    }

    void printQueue() const {
        *gWatchOut << "PortQueue: ";
        for(int val : PortQueue) {
            *gWatchOut << val << " ";
        }
        *gWatchOut << endl;
    }
};

#endif