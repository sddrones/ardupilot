#pragma once
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
//#include <iostream>
#include <cstdlib>

class AA_Redsun_FIFO {
public:
    // Constructor，InitializeFIFOtranslated
    AA_Redsun_FIFO(size_t capacity2) : capacity(capacity2), size(0), head(0), tail(0) {
        buffer = new uint8_t[capacity2];
    }

    // translated，translated
    ~AA_Redsun_FIFO();

    int reset();

    // translated，translated
    bool enqueue(const uint8_t& element) {
        if (size == capacity) {
            return false; // translated，translated
        }
        buffer[tail] = element;
        tail = (tail + 1) % capacity;
        size++;
        return true;
    }

    // translated，translated
    bool dequeue(uint8_t& element) {
        if (size == 0) {
            return false; // translated，translated
        }
        element = buffer[head];
        head = (head + 1) % capacity;
        size--;
        return true;
    }

    // translated
    size_t getSize() const {
        return size;
    }

    // translated
    size_t getCapacity() const {
        return capacity;
    }

    // translated
    bool isEmpty() const {
        return size == 0;
    }

    // translated
    bool isFull() const {
        return size == capacity;
    }

private:
    uint8_t* buffer; // translated
    size_t capacity; // translated
    size_t size; // translated
    size_t head; // translated
    size_t tail; // translated
};