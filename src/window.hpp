#ifndef _WINDOW_HPP_
#define _WINDOW_HPP_

#include <deque>

class CircularQueue {
private:
    std::deque<int> myQueue; // Queue, implemented using deque
    int maxSize;             // Maximum size of the queue
    int size;                // Current size of the queue

    // Enqueue operation with value
    void enqueue(int value) {
        if (size < maxSize) {
            myQueue.push_back(value);
            size++;
        } else {
            myQueue.pop_front();
            myQueue.push_back(value);
        }
    }

public:
    CircularQueue(int maxsize) : maxSize(maxsize), size(0) {
    }

    // Add 1 to the history window if a flit was sent in a cycle
    void addFlit() {
        enqueue(1);
    }

    // Add 0 to the history window if no flit was sent in a cycle
    void addNoFlit() {
        enqueue(0);
    }

    // Calculate the total number of flits sent in the history window
    int totalFlits() const {
        int sum = 0;
        for (auto num : myQueue) {
            sum += num;
        }
        return sum;
    }

    // Print the elements of the queue
    void printQueue() const {
        *gWatchOut  << "Queue elements: ";
        for (auto num : myQueue) {
            *gWatchOut  << num << " ";
        }
        *gWatchOut << endl;
    }
};

#endif