#include <gtest/gtest.h>
#include <array>

extern "C" {
#include "Reverse.h"
#include "Reverse_Cfg.h"
#include "PduR.h"
#include "PduR_Priv.h"
}

namespace {
unsigned transmissions;
Std_ReturnType transmitResult;
}

extern "C" Std_ReturnType PduR_Transmit(PduIdType path, const PduInfoType *info) {
    EXPECT_EQ(PDUR_Response_TX, path);
    EXPECT_GT(info->SduLength, 0u);
    ++transmissions;
    return transmitResult;
}

class ReverseTest : public testing::Test {
protected:
    PduLengthType space{};
    BufReq_ReturnType start(PduLengthType size) {
        return Reverse_StartOfReception(REVERSE_Request_RX, nullptr, size, &space);
    }
    void SetUp() override {
        transmissions = 0;
        transmitResult = E_OK;
    }
    void TearDown() override {
        Reverse_TpRxIndication(REVERSE_Request_RX, E_NOT_OK);
        Reverse_TpTxConfirmation(REVERSE_Response_TX, E_NOT_OK);
    }
};

TEST_F(ReverseTest, AcceptsUpTo4095BytesAndOnlyOneReception) {
    EXPECT_EQ(BUFREQ_E_NOT_OK, start(0));
    EXPECT_EQ(BUFREQ_E_OVFL, start(4096));
    EXPECT_EQ(BUFREQ_OK, start(4095));
    EXPECT_EQ(4095u, space);
    EXPECT_EQ(BUFREQ_E_NOT_OK, start(1));
}

TEST_F(ReverseTest, IncompleteReceptionReleasesBufferWithoutTransmitting) {
    ASSERT_EQ(BUFREQ_OK, start(3));
    Reverse_TpRxIndication(REVERSE_Request_RX, E_OK);
    EXPECT_EQ(0u, transmissions);
    EXPECT_EQ(BUFREQ_OK, start(1));
}

TEST_F(ReverseTest, ReversesAcrossChunksAndReplaysRetriedBytes) {
    std::array<uint8_t, 3> input{1, 2, 3};
    PduInfoType first{input.data(), nullptr, 1};
    PduInfoType second{input.data() + 1, nullptr, 2};
    ASSERT_EQ(BUFREQ_OK, start(3));
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyRxData(REVERSE_Request_RX, &first, &space));
    ASSERT_EQ(2u, space);
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyRxData(REVERSE_Request_RX, &second, &space));
    Reverse_TpRxIndication(REVERSE_Request_RX, E_OK);
    ASSERT_EQ(1u, transmissions);
    std::array<uint8_t, 2> output{};
    PduInfoType chunk{output.data(), nullptr, 2};
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyTxData(REVERSE_Response_TX, &chunk, nullptr, &space));
    EXPECT_EQ((std::array<uint8_t, 2>{3, 2}), output);
    RetryInfoType retry{TP_DATARETRY, 1};
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyTxData(REVERSE_Response_TX, &chunk, &retry, &space));
    EXPECT_EQ((std::array<uint8_t, 2>{2, 1}), output);
    EXPECT_EQ(0u, space);
    Reverse_TpTxConfirmation(REVERSE_Response_TX, E_OK);
    EXPECT_EQ(BUFREQ_OK, start(1));
}

TEST_F(ReverseTest, RejectsInvalidReceiveChunksWithoutLosingReception) {
    ASSERT_EQ(BUFREQ_OK, start(1));
    uint8_t input = 42;
    std::array<uint8_t, 2> oversizedInput{42, 43};
    PduInfoType wrongPath{&input, nullptr, 1};
    PduInfoType oversized{oversizedInput.data(), nullptr, oversizedInput.size()};
    PduInfoType valid{&input, nullptr, 1};

    EXPECT_EQ(BUFREQ_E_NOT_OK, Reverse_CopyRxData(REVERSE_Response_TX, &wrongPath, &space));
    EXPECT_EQ(BUFREQ_E_NOT_OK, Reverse_CopyRxData(REVERSE_Request_RX, &oversized, &space));
    EXPECT_EQ(1u, space);
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyRxData(REVERSE_Request_RX, &valid, &space));
    EXPECT_EQ(0u, space);
    Reverse_TpRxIndication(REVERSE_Request_RX, E_OK);
    EXPECT_EQ(1u, transmissions);
}

TEST_F(ReverseTest, RejectsInvalidTransmitChunksWithoutAdvancingPayload) {
    ASSERT_EQ(BUFREQ_OK, start(1));
    uint8_t input = 42;
    PduInfoType request{&input, nullptr, 1};
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyRxData(REVERSE_Request_RX, &request, &space));
    Reverse_TpRxIndication(REVERSE_Request_RX, E_OK);

    std::array<uint8_t, 2> output{};
    PduInfoType wrongPath{output.data(), nullptr, 1};
    PduInfoType oversized{output.data(), nullptr, output.size()};
    uint8_t byte = 0;
    PduInfoType valid{&byte, nullptr, 1};
    RetryInfoType retry{TP_DATARETRY, 1};

    EXPECT_EQ(BUFREQ_E_NOT_OK, Reverse_CopyTxData(REVERSE_Request_RX, &valid, nullptr, &space));
    EXPECT_EQ(BUFREQ_E_NOT_OK, Reverse_CopyTxData(REVERSE_Response_TX, &oversized, nullptr, &space));
    EXPECT_EQ(BUFREQ_E_NOT_OK, Reverse_CopyTxData(REVERSE_Response_TX, &wrongPath, &retry, &space));
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyTxData(REVERSE_Response_TX, &valid, nullptr, &space));
    EXPECT_EQ(42u, byte);
    EXPECT_EQ(0u, space);
}

TEST_F(ReverseTest, RouterFailureAllowsNextRequest) {
    ASSERT_EQ(BUFREQ_OK, start(1));
    uint8_t byte = 42;
    PduInfoType request{&byte, nullptr, 1};
    ASSERT_EQ(BUFREQ_OK, Reverse_CopyRxData(REVERSE_Request_RX, &request, &space));
    transmitResult = E_NOT_OK;
    Reverse_TpRxIndication(REVERSE_Request_RX, E_OK);
    EXPECT_EQ(1u, transmissions);
    EXPECT_EQ(BUFREQ_OK, start(1));
}
