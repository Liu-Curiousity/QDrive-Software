//
// Created by 26757 on 25-4-30.
//

#include "Storage_EmbeddedFlash.h"
#include <algorithm>
#include <cstring>

// FLASH中存放数据的区域,也用于烧录时擦除这些数据,注意:只读!
// __attribute__((section(".flash_data"))) uint8_t storage_buffer_to_erase[FLASH_PAGE_SIZE * 5];

Storage_EmbeddedFlash storage{0x0801D800, 0x00002800};     // 最后10KB作为储存空间
Storage_EmbeddedFlash DFU_storage{0x08003800, 0x00000800}; // Bootloader的最后2KB作为储存空间

bool Storage_EmbeddedFlash::valid_range(const uint32_t addr, const std::size_t count) const {
    return addr <= storage_size && count <= storage_size - addr;
}

bool Storage_EmbeddedFlash::write_page(const std::size_t page) {
    const uint32_t address = FLASH_BASE + page * FLASH_PAGE_SIZE;
    const auto flash = reinterpret_cast<const volatile uint8_t *>(address);

    // 如果全部相等则不写入
    uint32_t i = 0;
    while (i < FLASH_PAGE_SIZE && page_buffer[i] == flash[i]) ++i;
    if (i == FLASH_PAGE_SIZE) return true;

    if (HAL_FLASH_Unlock() != HAL_OK) return false; //解锁Flash

    FLASH_EraseInitTypeDef erase_struct{};
    erase_struct.TypeErase = FLASH_TYPEERASE_PAGES; // 标明Flash执行页面只做擦除操作
    erase_struct.Banks = FLASH_BANK_1;
    erase_struct.Page = page; // 声明要擦除的地址
    erase_struct.NbPages = 1; // 说明要擦除的页数,此参数必须是Min_Data = 1和Max_Data =(最大页数-初始页的值)之间的值
    uint32_t page_error = 0; // 设置page_error,如果出现错误这个变量会被设置为出错的FLASH地址
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);
    bool success = HAL_FLASHEx_Erase(&erase_struct, &page_error) == HAL_OK; // 调用擦除函数擦除

    for (uint32_t i = 0; success && i < FLASH_PAGE_SIZE; i += sizeof(uint64_t)) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        success = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + i,
                                    *reinterpret_cast<uint64_t *>(page_buffer + i)) == HAL_OK;
        __set_PRIMASK(primask);
    }

    // 锁住Flash
    if (HAL_FLASH_Lock() != HAL_OK || !success) return false;

    // 校验存储值
    for (uint32_t i = 0; i < FLASH_PAGE_SIZE; ++i) {
        if (page_buffer[i] != flash[i]) return false;
    }
    return true;
}

bool Storage_EmbeddedFlash::write(const uint32_t addr, void *buff, const std::size_t count) {
    const WriteItem item{.address = addr, .data = buff, .size = count};
    return write_items(&item, 1);
}

bool Storage_EmbeddedFlash::write_items(const WriteItem *items, const std::size_t count) {
    if (count && !items) return false;

    for (uint32_t page = (STORAGE_ADDRESS_BASE - FLASH_BASE) / FLASH_PAGE_SIZE, page_address;
         (page_address = FLASH_BASE + page * FLASH_PAGE_SIZE) < STORAGE_ADDRESS_BASE + storage_size; ++page) {
        bool touched = false;
        for (std::size_t i = 0; i < count; ++i) {
            const auto& item = items[i];
            if (!valid_range(item.address, item.size) || (item.size && !item.data)) return false;
            const uint32_t item_address = STORAGE_ADDRESS_BASE + item.address;
            const uint32_t begin = std::max(item_address, page_address);
            const uint32_t end = std::min(item_address + item.size, page_address + FLASH_PAGE_SIZE);
            if (begin < end) {
                if (!touched) {
                    const auto flash = reinterpret_cast<volatile const uint8_t *>(page_address);
                    for (uint32_t j = 0; j < FLASH_PAGE_SIZE; ++j) page_buffer[j] = flash[j];
                    touched = true;
                }
                std::memcpy(page_buffer + begin - page_address,
                            static_cast<const uint8_t *>(item.data) + begin - item_address, end - begin);
            }
        }
        if (touched && !write_page(page)) return false;
    }
    return true;
}

bool Storage_EmbeddedFlash::read(const uint32_t addr, void *buff, std::size_t count) {
    if (!buff || !valid_range(addr, count)) return false;

    const auto sources = reinterpret_cast<volatile const uint8_t *>(STORAGE_ADDRESS_BASE + addr);
    const auto bytes = static_cast<uint8_t *>(buff);
    for (uint32_t i = 0; i < count; i++) {
        bytes[i] = sources[i];
    }
    return true;
}
