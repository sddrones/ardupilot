#include <AA_Redsun/AA_Redsun_FIFO.h>

int AA_Redsun_FIFO::reset() {
    size = 0;
    head = 0;
    tail = 0;
    return 0;
}

// translated，translated
AA_Redsun_FIFO::~AA_Redsun_FIFO() {
    delete[] buffer;
}