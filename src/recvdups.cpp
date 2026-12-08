#include "recvdups.h"

#include "defines.h"
#include "log.h"
#ifdef ARDUINO
#include <Arduino.h>
#endif

#include <cstring>

namespace espmeshmesh {

static const char *TAG = "espmeshmesh.recvdups";

static int findOldestIndex(const RecvDupPacket *duplicates, int count, uint32_t now) {
    int oldest = 0;
    for (int i = 1; i < count; i++) {
        if (elapsedMs(now, duplicates[i].time) >
            elapsedMs(now, duplicates[oldest].time)) {
            oldest = i;
        }
    }
    return oldest;
}

RecvDups::RecvDups() {
    clear();
};

#if LIB_LOG_LEVEL >= LIB_LOG_LEVEL_VERBOSE
void RecvDups::printDuplicateTable(uint32_t now) {
    LIB_LOGD(TAG, "Duplicate table size: %d", mFirstFreeAddressIndex);
    for(int i=0; i<mFirstFreeAddressIndex; i++) {
        LIB_LOGD(TAG, "Duplicate table[%d]: address: %06lX:%d, maxSeqno: %d, bitmap: %08lX, time: %d", i, mDuplicates[i].address, mDuplicates[i].handle, mDuplicates[i].maxSeqno, (unsigned long) mDuplicates[i].seenBitmap, now-mDuplicates[i].time);
    }
}
#endif

void RecvDups::loop() {
    uint32_t now=millis();
    if(elapsedMs(now, mDuplicateTableTime) > 30000) {
        mDuplicateTableTime = now;
        for (int i = 0; i < mFirstFreeAddressIndex; ) {
            if (elapsedMs(now, mDuplicates[i].time) > 30000) {
                deleteDuplicate(i);
            } else {
                i++;
            }
        }
    }
#if LIB_LOG_LEVEL >= LIB_LOG_LEVEL_VERBOSE
    if(mDebug && elapsedMs(now, mLastPrintTime) > 30000) {
        mLastPrintTime = now;
        printDuplicateTable(now);
    }
#endif
}

void RecvDups::clear() {
    memset(&mDuplicates, 0, sizeof(RecvDupPacket)*TABLE_TABLE_SIZE);
    mFirstFreeAddressIndex = 0;
    mDuplicateTableTime = millis();
}

bool RecvDups::checkDuplicateTable(uint32_t address, uint16_t handle, uint16_t seqno) {
    uint32_t now = millis();
    int foundrow = -1;

    // Check if the address is already in the table
    for(int i=0; i<mFirstFreeAddressIndex; i++) {
        if(mDuplicates[i].address == address && mDuplicates[i].handle == handle) {
            foundrow = i;
            break;
        }
    }

    if(foundrow < 0) {
        if(mFirstFreeAddressIndex >= TABLE_TABLE_SIZE) {
            int oldest = findOldestIndex(mDuplicates, mFirstFreeAddressIndex, now);
            LIB_LOGW(TAG, "Duplicate table full, evicting %06lX:%04X for %06lX:%04X",
                     mDuplicates[oldest].address, mDuplicates[oldest].handle, address, handle);
            deleteDuplicate(oldest);
        }
        foundrow = mFirstFreeAddressIndex;
        mFirstFreeAddressIndex++;
        mDuplicates[foundrow].time = now;
        mDuplicates[foundrow].address = address;
        mDuplicates[foundrow].handle = handle;
        mDuplicates[foundrow].maxSeqno = seqno;
        mDuplicates[foundrow].seenBitmap = 1;
        return false;
    }

    RecvDupPacket &row = mDuplicates[foundrow];
    row.time = now;
    int16_t delta = (int16_t)(uint16_t)(seqno - row.maxSeqno);

    if (delta > 0) {
        // Ahead of the window: slide it and mark the new seqno as seen.
        row.seenBitmap = delta >= RECVDUPS_WINDOW ? 1 : ((row.seenBitmap << delta) | 1);
        row.maxSeqno = seqno;
        return false;
    }

    uint16_t offset = (uint16_t)(-delta);
    if (offset >= RECVDUPS_WINDOW) {
        // Far behind the window: the sender restarted its sequence (reboot, random
        // initial seqno). Like the 1.7 filter, accept it and restart the window.
        row.seenBitmap = 1;
        row.maxSeqno = seqno;
        return false;
    }

    // Inside the window: exact duplicate detection, out-of-order packets are accepted once.
    uint32_t mask = 1UL << offset;
    if (row.seenBitmap & mask) {
        return true;
    }
    row.seenBitmap |= mask;
    return false;
}

void RecvDups::deleteDuplicate(int index) {
    // Check if the index is valid
    if(index < 0 || index >= mFirstFreeAddressIndex) return;
    // If the index is not the last one, move the last one to the index
    if(index != mFirstFreeAddressIndex-1) {
        mDuplicates[index] = mDuplicates[mFirstFreeAddressIndex-1];
    }
    // Decrease the first free address index
    mFirstFreeAddressIndex--;
}

}  // namespace espmeshmesh
