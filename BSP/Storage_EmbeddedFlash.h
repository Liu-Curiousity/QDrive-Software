/**
 * @brief 		Storage_EmbeddedFlash.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        25-4-30
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于25-4-30
 * */

#ifndef STORAGE_EMBEDDEDFLASH_H
#define STORAGE_EMBEDDEDFLASH_H

#include "Storage.h"

class Storage_EmbeddedFlash final : public Storage {
public:
    Storage_EmbeddedFlash(const uint32_t STORAGE_ADDRESS_BASE, const uint32_t StorageSize) :
        Storage(StorageSize), STORAGE_ADDRESS_BASE(STORAGE_ADDRESS_BASE) {}

    void init() override { initialized = true; }

    bool write(uint32_t addr, void *buff, std::size_t count) override;

    bool write_items(const WriteItem *items, std::size_t count) override;

    bool read(uint32_t addr, void *buff, std::size_t count) override;

private:
    const uint32_t STORAGE_ADDRESS_BASE; // 存储起始地址
    alignas(8) inline static uint8_t page_buffer[FLASH_PAGE_SIZE]{};

    bool valid_range(uint32_t addr, std::size_t count) const;

    static bool write_page(std::size_t page);
};

extern Storage_EmbeddedFlash storage;
extern Storage_EmbeddedFlash DFU_storage;

#endif //STORAGE_EMBEDDEDFLASH_H
