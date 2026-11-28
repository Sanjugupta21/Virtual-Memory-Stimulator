#include <iostream>
#include <fstream>
#include <vector>
#include <array>
#include <cstdint>
#include <cstring>
#include <chrono>
#include <iomanip>

#ifdef _WIN32
#include <windows.h>
#endif

class VMTable {
public:
    VMTable(size_t size)
        : size_(size), pageNums_(size, -1), frameNums_(size, -1), entryAges_(size, 0),
          pageFaultCount_(0), tlbHitCount_(0), tlbMissCount_(0) {}

    int& pageNumAt(size_t i) { return pageNums_[i]; }
    int& frameNumAt(size_t i) { return frameNums_[i]; }
    int& ageAt(size_t i)      { return entryAges_[i]; }
    size_t length() const      { return size_; }
    void incPageFault()        { ++pageFaultCount_; }
    void incTLBHit()           { ++tlbHitCount_; }
    void incTLBMiss()          { ++tlbMissCount_; }

    int pageFaultCount() const { return pageFaultCount_; }
    int tlbHitCount() const    { return tlbHitCount_; }
    int tlbMissCount() const   { return tlbMissCount_; }

private:
    size_t size_;
    std::vector<int> pageNums_;
    std::vector<int> frameNums_;
    std::vector<int> entryAges_;
    int pageFaultCount_;
    int tlbHitCount_;
    int tlbMissCount_;
};

class DRAM {
public:
    static constexpr size_t FRAME_SIZE = 256;
    DRAM(size_t totalFrames)
        : memory_(totalFrames, std::vector<int8_t>(FRAME_SIZE, 0)) {}

    std::vector<int8_t>& operator[](size_t frame) { return memory_[frame]; }

private:
    std::vector<std::vector<int8_t>> memory_;
};

class VMSimulator {
public:
    enum class TLBAlgo { FIFO = 1, LRU = 2, CLOCK = 3 };

    VMSimulator(const std::string& addrFile)
        : tlb_(TLB_SIZE), pageTable_(PAGE_TABLE_SIZE), dram_(TOTAL_FRAME_COUNT),
          addressFileName_(addrFile), nextTLBentry_(0), nextPage_(0), nextFrame_(0),
          displayAll_(false), algo_(TLBAlgo::FIFO), totalTranslations_(0), totalBackstoreTime_(0),
          clockHand_(0), tlbRefBits_(TLB_SIZE, false) {}

    bool init() {
        backingStore_.open("BACKING_STORE.bin", std::ios::binary);
        if (!backingStore_) {
            std::cerr << "Error opening BACKING_STORE.bin\n";
            return false;
        }
        addressFile_.open(addressFileName_);
        if (!addressFile_) {
            std::cerr << "Error opening " << addressFileName_ << "\n";
            return false;
        }
        return true;
    }

    void run() {
        printWelcome();
        promptDisplay();
        promptAlgo();

        int virtualAddr;
        while (addressFile_ >> virtualAddr) {
            auto pageNum = (virtualAddr & PAGE_MASK) >> SHIFT;
            auto offset  = virtualAddr & OFFSET_MASK;
            translate(pageNum, offset, virtualAddr);
            ++totalTranslations_;
        }
        printStats();
    }

private:
    static constexpr size_t FRAME_SIZE        = 256;
    static constexpr size_t TOTAL_FRAME_COUNT = 256;
    static constexpr uint32_t PAGE_MASK       = 0xFF00;
    static constexpr uint32_t OFFSET_MASK     = 0xFF;
    static constexpr int SHIFT                = 8;
    static constexpr size_t TLB_SIZE          = 16;
    static constexpr size_t PAGE_TABLE_SIZE   = 256;

    VMTable tlb_;
    VMTable pageTable_;
    DRAM dram_;
    std::ifstream addressFile_;
    std::ifstream backingStore_;
    std::string addressFileName_;

    size_t nextTLBentry_;
    size_t nextPage_;
    size_t nextFrame_;
    bool displayAll_;
    TLBAlgo algo_;

    size_t totalTranslations_;
    double totalBackstoreTime_;

    // For CLOCK algorithm
    size_t clockHand_;
    std::vector<bool> tlbRefBits_;

    void printWelcome() {
        std::cout << "\nWelcome to VM Simulator v2.0";
        std::cout << "\nLogical pages: " << PAGE_TABLE_SIZE
                  << "\nPage size: "   << FRAME_SIZE
                  << "\nTLB size: "    << TLB_SIZE
                  << "\nPhysical frames: " << TOTAL_FRAME_COUNT;
    }

    void promptDisplay() {
        char c;
        do {
            std::cout << "\nDisplay all addresses? [y/n]: ";
            std::cin >> c;
        } while (c!='y' && c!='n');
        displayAll_ = (c=='y');
    }

    void promptAlgo() {
        char c;
        do {
            std::cout << "Choose TLB strategy [1=FIFO,2=LRU,3=CLOCK]: ";
            std::cin >> c;
        } while (c!='1' && c!='2' && c!='3');
        algo_ = (c=='1' ? TLBAlgo::FIFO : (c=='2' ? TLBAlgo::LRU : TLBAlgo::CLOCK));
    }

    void translate(uint32_t pageNum, uint32_t offset, int virtAddr) {
        int frameNum = -1;
        // TLB lookup
        for (size_t i = 0; i < nextTLBentry_; ++i) {
            if (tlb_.pageNumAt(i) == static_cast<int>(pageNum)) {
                frameNum = tlb_.frameNumAt(i);
                tlb_.incTLBHit();
                if (algo_ == TLBAlgo::CLOCK) tlbRefBits_[i] = true;
                break;
            }
        }
        // TLB miss
        if (frameNum < 0) {
            tlb_.incTLBMiss();
            // page table lookup
            for (size_t i = 0; i < nextPage_; ++i) {
                if (pageTable_.pageNumAt(i) == static_cast<int>(pageNum)) {
                    frameNum = pageTable_.frameNumAt(i);
                    break;
                }
            }
            // page fault
            if (frameNum < 0) {
                pageTable_.incPageFault();
                auto t0 = std::chrono::high_resolution_clock::now();
                loadFromBacking(pageNum);
                auto t1 = std::chrono::high_resolution_clock::now();
                totalBackstoreTime_ += std::chrono::duration<double>(t1 - t0).count();
                frameNum = nextFrame_ - 1;
            }
        }
        // Insert into TLB
        if (algo_ == TLBAlgo::FIFO) fifoInsert(pageNum, frameNum);
        else if (algo_ == TLBAlgo::LRU) lruInsert(pageNum, frameNum);
        else clockInsert(pageNum, frameNum);

        // Fetch value
        int8_t value = dram_[frameNum][offset];
        int physAddr = (frameNum << SHIFT) | offset;
        if (displayAll_) {
            std::cout << "\nVA:" << virtAddr
                      << " PA:" << physAddr
                      << " Val:" << static_cast<int>(value);
        }
    }

    void loadFromBacking(uint32_t pageNum) {
        backingStore_.seekg(pageNum * FRAME_SIZE, std::ios::beg);
        std::vector<int8_t> buffer(FRAME_SIZE);
        backingStore_.read(reinterpret_cast<char*>(buffer.data()), FRAME_SIZE);
        for (size_t i = 0; i < FRAME_SIZE; ++i) dram_[nextFrame_][i] = buffer[i];
        pageTable_.pageNumAt(nextPage_) = pageNum;
        pageTable_.frameNumAt(nextPage_) = nextFrame_;
        ++nextPage_;
        ++nextFrame_;
    }

    void fifoInsert(uint32_t pageNum, uint32_t frameNum) {
        size_t i = 0;
        for (; i < nextTLBentry_; ++i)
            if (tlb_.pageNumAt(i) == static_cast<int>(pageNum)) return;
        if (nextTLBentry_ < TLB_SIZE) {
            tlb_.pageNumAt(nextTLBentry_) = pageNum;
            tlb_.frameNumAt(nextTLBentry_) = frameNum;
            ++nextTLBentry_;
        } else {
            for (size_t j = 0; j + 1 < TLB_SIZE; ++j) {
                tlb_.pageNumAt(j) = tlb_.pageNumAt(j + 1);
                tlb_.frameNumAt(j) = tlb_.frameNumAt(j + 1);
            }
            tlb_.pageNumAt(TLB_SIZE - 1) = pageNum;
            tlb_.frameNumAt(TLB_SIZE - 1) = frameNum;
        }
    }

    void lruInsert(uint32_t pageNum, uint32_t frameNum) {
        bool found = false, freeSpot = false;
        size_t replaceIdx = 0;
        for (size_t i = 0; i < TLB_SIZE; ++i) {
            if (tlb_.pageNumAt(i) == static_cast<int>(pageNum)) {
                tlb_.ageAt(i) = 0;
                found = true;
            } else if (tlb_.pageNumAt(i) < 0 && !freeSpot) {
                freeSpot = true; replaceIdx = i;
            } else {
                tlb_.ageAt(i)++;
            }
        }
        if (found) return;
        if (freeSpot) {
            tlb_.pageNumAt(replaceIdx) = pageNum;
            tlb_.frameNumAt(replaceIdx) = frameNum;
            tlb_.ageAt(replaceIdx) = 0;
            ++nextTLBentry_;
        } else {
            int maxAge = -1; size_t idx = 0;
            for (size_t i = 0; i < TLB_SIZE; ++i) {
                if (tlb_.ageAt(i) > maxAge) { maxAge = tlb_.ageAt(i); idx = i; }
            }
            tlb_.pageNumAt(idx) = pageNum;
            tlb_.frameNumAt(idx) = frameNum;
            tlb_.ageAt(idx) = 0;
        }
    }

    void clockInsert(uint32_t pageNum, uint32_t frameNum) {
        // Check if already in TLB
        for (size_t i = 0; i < nextTLBentry_; ++i) {
            if (tlb_.pageNumAt(i) == static_cast<int>(pageNum)) {
                tlbRefBits_[i] = true; // give second chance
                return;
            }
        }
        // If space remains, add directly
        if (nextTLBentry_ < TLB_SIZE) {
            tlb_.pageNumAt(nextTLBentry_) = pageNum;
            tlb_.frameNumAt(nextTLBentry_) = frameNum;
            tlbRefBits_[nextTLBentry_] = true;
            ++nextTLBentry_;
            return;
        }
        // Otherwise use clock algorithm
        while (true) {
            if (!tlbRefBits_[clockHand_]) {
                // replace at clockHand_
                tlb_.pageNumAt(clockHand_) = pageNum;
                tlb_.frameNumAt(clockHand_) = frameNum;
                tlbRefBits_[clockHand_] = true;
                clockHand_ = (clockHand_ + 1) % TLB_SIZE;
                break;
            }
            // give second chance
            tlbRefBits_[clockHand_] = false;
            clockHand_ = (clockHand_ + 1) % TLB_SIZE;
        }
    }

    void printStats() {
        std::cout << "\n---------------------------------";
        std::cout << "\nTranslated addresses: " << totalTranslations_;
        std::cout << "\nPage Faults: "         << pageTable_.pageFaultCount();
        std::cout << std::fixed << std::setprecision(3)
                  << "\nFault Rate: "  << (100.0 * pageTable_.pageFaultCount() / totalTranslations_) << "%";
        std::cout << "\nTLB Hits: "           << tlb_.tlbHitCount();
        std::cout << std::fixed << std::setprecision(3)
                  << "\nTLB Hit Rate: " << (100.0 * tlb_.tlbHitCount() / totalTranslations_) << "%";
        std::cout << std::fixed << std::setprecision(3)
                  << "\nAvg Backstore Time: " << (totalBackstoreTime_ * 1e6 / pageTable_.pageFaultCount()) << " microsec";
        std::cout << "\n---------------------------------\n";
    }
};

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " [address_file]\n";
        return 1;
    }
    VMSimulator sim(argv[1]);
    if (!sim.init()) return 1;
    sim.run();
    return 0;
}

#ifdef _WIN32
extern "C" __declspec(dllexport)
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {
    return main(__argc, __argv);
}
#endif
