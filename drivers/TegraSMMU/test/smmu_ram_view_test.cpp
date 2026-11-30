// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "smmu_ram_view_stubs.h"

#include <gtest/gtest.h>

#include <cstdlib>
#include <cstring>
#include <functional>
#include <vector>

#include "drivers/TegraSMMU/TegraSMMURamView.h"

namespace {
uint64_t gNextPa = 0x90000000ULL;
unsigned gDmaLive = 0;
unsigned gDmaFrees = 0;
std::vector<size_t> gDmaSizes;
std::function<void()> gOnDmaAlloc;

class SmmuRamViewTest : public testing::Test {
protected:
    void SetUp() override
    {
        switch_test_locks_held = 0;
        switch_test_allocs_under_lock = 0;
        switch_test_frees_under_lock = 0;
        switch_test_heap_live = 0;
        gNextPa = 0x90000000ULL;
        gDmaLive = 0;
        gDmaFrees = 0;
        gDmaSizes.clear();
        gOnDmaAlloc = nullptr;
    }
};

TEST_F(SmmuRamViewTest, ReserveTablesGuardsBelowRamBaseAndUsesBoundedChunksUnlocked)
{
    TegraSMMURamView view;
    ASSERT_TRUE(view.init(TEGRA_SMMU_ASID_GPU_LOW, TEGRA_SMMU_ASID_GPU_HIGH));
    gDmaSizes.clear();

    EXPECT_TRUE(view.reserveTables(0));
    EXPECT_TRUE(view.reserveTables(0x80000000ULL));
    EXPECT_TRUE(gDmaSizes.empty());
    EXPECT_EQ(switch_test_allocs_under_lock, 0u);

    ASSERT_TRUE(view.reserveTables(0x80000000ULL + 20ULL * TegraSMMUDomain::kSpan));
    EXPECT_EQ(switch_test_allocs_under_lock, 0u);
    EXPECT_EQ(switch_test_frees_under_lock, 0u);
    ASSERT_EQ(gDmaSizes.size(), 2u);
    for (const size_t bytes : gDmaSizes) {
        EXPECT_GE(bytes, 16ULL * 1024);
        EXPECT_LE(bytes, 64ULL * 1024);
    }
    EXPECT_EQ(gDmaSizes[0], 64ULL * 1024);
    EXPECT_EQ(gDmaSizes[1], 16ULL * 1024);
}

TEST_F(SmmuRamViewTest, HoldDropsLockDuringTableAllocationAndFreesRacingLoser)
{
    TegraSMMURamView view;
    ASSERT_TRUE(view.init(TEGRA_SMMU_ASID_GPU_LOW, TEGRA_SMMU_ASID_GPU_HIGH));
    gDmaSizes.clear();
    const uint64_t targetPa = 0x80001000ULL;

    bool injected = false;
    gOnDmaAlloc = [&] {
        if (injected)
            return;
        injected = true;
        EXPECT_EQ(switch_test_locks_held, 0u);
        ASSERT_TRUE(view.hold(targetPa, TegraSMMUDomain::kPage));
    };

    ASSERT_TRUE(view.hold(targetPa, TegraSMMUDomain::kPage));
    EXPECT_TRUE(injected);
    EXPECT_EQ(switch_test_allocs_under_lock, 0u);
    EXPECT_EQ(switch_test_frees_under_lock, 0u);
    EXPECT_GE(gDmaFrees, 1u) << "the losing concurrent chunk must be freed";
    for (const size_t bytes : gDmaSizes) {
        EXPECT_GE(bytes, 16ULL * 1024);
        EXPECT_LE(bytes, 64ULL * 1024);
    }

    view.release(targetPa, TegraSMMUDomain::kPage);
    view.release(targetPa, TegraSMMUDomain::kPage);
}
}  // namespace

bool switch_dma_alloc(switch_dma_buffer *out, size_t size, uint64_t, IOOptionBits)
{
    if (switch_test_locks_held)
        ++switch_test_allocs_under_lock;
    if (gOnDmaAlloc)
        gOnDmaAlloc();
    void *mem = nullptr;
    if (posix_memalign(&mem, 4096, size) != 0)
        return false;
    memset(mem, 0, size);
    out->memory = nullptr;
    out->va = static_cast<uint8_t *>(mem);
    out->pa = gNextPa;
    out->size = size;
    gNextPa += (size + 4095) & ~size_t{4095};
    gDmaSizes.push_back(size);
    ++gDmaLive;
    return true;
}

void switch_dma_free(switch_dma_buffer *buffer)
{
    if (!buffer || !buffer->va)
        return;
    if (switch_test_locks_held)
        ++switch_test_frees_under_lock;
    free(buffer->va);
    *buffer = {};
    --gDmaLive;
    ++gDmaFrees;
}

extern "C" {
void tegra_smmu_flush(uint32_t)
{}

void switch_smmu_flush_tables(uint32_t, const switch_smmu_table_flush *, uint32_t)
{}

uint32_t tegra_smmu_fault_ptb(void)
{
    return 0xe0080004u;
}

int tegra_smmu_attach(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, char *, size_t)
{
    return 0;
}

int tegra_smmu_attach_split(const uint32_t[4], const uint32_t[4], uint32_t, uint32_t, uint32_t, bool, char *, size_t)
{
    return 0;
}
}
