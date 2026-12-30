/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Unit tests for sim_io_link.c: the SimLink receive task (via SIM_IO_RxTask,
 * which also exercises the static frame checker), the transmit socket
 * (SIM_IO_OpenTx) and THRUSTER_CMD framing (SIM_IO_SendThrusterCmd).
 *
 * The rx task loops forever by design. The tests script OS_SocketRecvFrom and
 * end the task with a longjmp when the script (or a delay budget) is used up.
 * The README / ICD behaviour each test checks is named in its comment.
 */
#include <string.h>

#include "sim_io_test_utils.h"

static const uint8 IcdSyncBytes[4] = {'S', 'L', 'K', '2'};

static uint32 GoodFrame(uint8 *Buf, uint32 Seq, double SimTime)
{
    SIMLINK_SimState_t State;
    SIO_UT_FillState(&State, Seq);
    return SIO_UT_BuildSimState(Buf, Seq, SimTime, &State);
}

/* Queue one frame, run the rx task, expect one reject with the reason text in the event */
static void ExpectRejected(const uint8 *Buf, uint32 Len, const char *Why, uint32 *CounterExpected)
{
    const SIO_UT_Event_t *E;

    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIO_UT_NumPubs, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxGood, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadFrame + SIM_IO_Data.HkTlm.RxBadCrc, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.LastRxSeq, 0); /* never applied */
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_FRAME_ERR_EID), 1);
    E = SIO_UT_FindEvent(SIM_IO_RX_FRAME_ERR_EID);
    if (E != NULL)
    {
        UtAssert_True(strstr(E->Text, Why) != NULL, "event names the reason '%s': %s", Why, E->Text);
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_ERROR);
    }
    (void)CounterExpected;
}

/* ======================================================= receive path */

/* README Tasks / ICD: a valid SIM_STATE frame is published once, with its Seq, sim time and payload intact */
/* Verifies: FSW-SIO-003, FSW-SIO-005 */
void Test_Rx_ValidFramePublishedWithSeq(void)
{
    SIMLINK_SimState_t State;
    uint8              Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32             Len;
    const SIO_UT_Pub_t *P;

    SIO_UT_FillState(&State, 3);
    Len = SIO_UT_BuildSimState(Buf, 100, 12.5, &State);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 1);
    P = SIO_UT_NthPub(SIO_UT_PUB_SIM_STATE, 0);
    UtAssert_UINT32_EQ(P->State.Seq, 100);
    UtAssert_DoubleCmpAbs(P->State.SimTime_s, 12.5, 0.0, "SimTime_s");
    UtAssert_MemCmp(&P->State.State, &State, sizeof(State), "SIM_STATE payload is the frame payload, bit for bit");
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxGood, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadFrame, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadCrc, 0);
    UtAssert_STUB_COUNT(CFE_SB_TimeStampMsg, 1);
    UtAssert_STUB_COUNT(CFE_SB_TransmitMsg, 1);
}

/* README Tasks: the rx task binds the configured listen port and announces it */
void Test_Rx_BindsConfiguredPortAndReportsReady(void)
{
    const SIO_UT_Event_t *E;

    SIM_IO_Data.Cfg.ListenPort = 6123;
    SIO_UT_RunRxTask();

    UtAssert_STUB_COUNT(OS_SocketOpen, 1);
    UtAssert_STUB_COUNT(OS_SocketBind, 1);
    UtAssert_UINT32_EQ(SIO_UT_Init.NumPorts, 1);
    UtAssert_UINT32_EQ(SIO_UT_Init.Ports[0], 6123);
    E = SIO_UT_FindEvent(SIM_IO_RX_READY_INF_EID);
    UtAssert_True(E != NULL && strstr(E->Text, "6123") != NULL, "ready event names the port");
}

/* ICD: every valid frame in a run is published exactly once, in order */
/* Verifies: FSW-SIO-003 */
void Test_Rx_EachValidFramePublishedExactlyOnce(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len, i;

    for (i = 5; i <= 8; i++)
    {
        Len = GoodFrame(Buf, i, 0.2 * i);
        SIO_UT_QueueFrame(Buf, Len);
    }
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 4);
    for (i = 0; i < 4; i++)
        UtAssert_UINT32_EQ(SIO_UT_NthPub(SIO_UT_PUB_SIM_STATE, i)->State.Seq, 5 + i);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxGood, 4);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
}

/* README HK / ICD: the "last received" identity (link watchdog source for HK) follows each good frame */
/* Verifies: FSW-SIO-005 */
void Test_Rx_UpdatesLastRxSeqAndSimTime(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len;

    Len = GoodFrame(Buf, 20, 4.0);
    SIO_UT_QueueFrame(Buf, Len);
    Len = GoodFrame(Buf, 21, 4.2);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.LastRxSeq, 21);
    UtAssert_DoubleCmpAbs(SIM_IO_Data.LastRxSimTime_s, 4.2, 0.0, "LastRxSimTime_s");
    UtAssert_STUB_COUNT(OS_MutSemTake, 2); /* the shared identity is written under the mutex */
    UtAssert_STUB_COUNT(OS_MutSemGive, 2);
}

/* ICD: a frame with a wrong sync word is dropped, counted as a bad frame, evented, never applied */
/* Verifies: FSW-SIO-002 */
void Test_Rx_BadSyncWordRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    Buf[0] ^= 0xFF;
    SIO_UT_FixCrc(Buf, Len); /* a valid CRC must not rescue it */
    ExpectRejected(Buf, Len, "sync word", NULL);
}

/* ICD: a frame of another SimLink version is dropped */
/* Verifies: FSW-SIO-002 */
void Test_Rx_WrongVersionRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    Buf[4] = (uint8)(SIMLINK_VERSION - 1);
    SIO_UT_FixCrc(Buf, Len);
    ExpectRejected(Buf, Len, "version", NULL);
}

/* ICD: a frame of the wrong type (a THRUSTER_CMD echoed back, say) is dropped */
/* Verifies: FSW-SIO-002 */
void Test_Rx_WrongTypeRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    Buf[6] = (uint8)SIMLINK_TYPE_THRUSTER_CMD;
    SIO_UT_FixCrc(Buf, Len);
    ExpectRejected(Buf, Len, "type", NULL);
}

/* ICD: a header Length that disagrees with the datagram size is dropped */
/* Verifies: FSW-SIO-002 */
void Test_Rx_HeaderLengthMismatchRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    Buf[12] = (uint8)(Buf[12] + 4);
    SIO_UT_FixCrc(Buf, Len);
    ExpectRejected(Buf, Len, "header length", NULL);
}

/* ICD: a datagram one byte short of a SIM_STATE frame is dropped */
/* Verifies: FSW-SIO-002 */
void Test_Rx_ShortDatagramRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    ExpectRejected(Buf, Len - 1, "length", NULL);
}

/* ICD: an over-long datagram is dropped */
/* Verifies: FSW-SIO-002 */
void Test_Rx_LongDatagramRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    memset(Buf + Len, 0, 8);
    ExpectRejected(Buf, Len + 8, "length", NULL);
}

/* ICD: an empty datagram is dropped without reading beyond it */
/* Verifies: FSW-SIO-002 */
void Test_Rx_EmptyDatagramRejected(void)
{
    uint8 Buf[SIMLINK_MAX_FRAME_BYTES] = {0};

    ExpectRejected(Buf, 0, "length", NULL);
}

/* ICD / README HK: a CRC error is dropped and counted in RxBadCrc (not RxBadFrame), evented */
/* Verifies: FSW-SIO-002, FSW-SIO-005 */
void Test_Rx_BadCrcRejectedAndCountedSeparately(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    Buf[40] ^= 0x01; /* one flipped payload bit */
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadCrc, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadFrame, 0);
    UtAssert_UINT32_EQ(SIO_UT_NumPubs, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.LastRxSeq, 0);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_FRAME_ERR_EID), 1);
    UtAssert_True(strstr(SIO_UT_FindEvent(SIM_IO_RX_FRAME_ERR_EID)->Text, "CRC") != NULL, "event names the CRC");
}

/* ICD: a frame that fails in the trailer (CRC bytes themselves flipped) is also dropped */
/* Verifies: FSW-SIO-002 */
void Test_Rx_CorruptTrailerCrcRejected(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.0);

    Buf[Len - 4] ^= 0x80;
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadCrc, 1);
    UtAssert_UINT32_EQ(SIO_UT_NumPubs, 0);
}

/* README Tasks: "A bad frame is reported once per run of bad frames; HK counts each one" */
/* Verifies: FSW-SIO-002, FSW-SIO-005 */
void Test_Rx_BadFramesReportedOncePerRunButAllCounted(void)
{
    uint8  Good[SIMLINK_MAX_FRAME_BYTES];
    uint8  Bad[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Good, 1, 0.0);

    memcpy(Bad, Good, Len);
    Bad[0] ^= 0xFF; /* sync */

    SIO_UT_QueueFrame(Bad, Len);
    SIO_UT_QueueFrame(Bad, Len - 1); /* different reason, same run */
    SIO_UT_QueueFrame(Bad, Len);
    SIO_UT_RunRxTask();
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadFrame, 3);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_FRAME_ERR_EID), 1);

    /* a good frame ends the run: the next bad frame is reported again */
    SIO_UT_NumEvents = 0;
    SIO_UT_QueueFrame(Good, Len);
    SIO_UT_QueueFrame(Bad, Len);
    SIO_UT_RunRxTask();
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadFrame, 4);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_FRAME_ERR_EID), 1);
}

/* README Tasks: a rejected frame must not disturb the stored last-good frame (the link watchdog source) */
/* Verifies: FSW-SIO-002 */
void Test_Rx_RejectedFrameLeavesLastGoodUntouched(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 10, 2.0);

    SIO_UT_QueueFrame(Buf, Len);
    Len = GoodFrame(Buf, 11, 2.2);
    Buf[50] ^= 0x10; /* bad CRC */
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.LastRxSeq, 10);
    UtAssert_DoubleCmpAbs(SIM_IO_Data.LastRxSimTime_s, 2.0, 0.0, "LastRxSimTime_s");
    UtAssert_UINT32_EQ(SIM_IO_Data.SimStateMsg.Seq, 10);
    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 1);
}

/* README HK: a skipped Seq is counted as a gap, and the frame is still published */
/* Verifies: FSW-SIO-005, FSW-SIO-003 */
void Test_Rx_SequenceGapCounted(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len, Seqs[3] = {1, 2, 5}, i;

    for (i = 0; i < 3; i++)
    {
        Len = GoodFrame(Buf, Seqs[i], 0.2 * Seqs[i]);
        SIO_UT_QueueFrame(Buf, Len);
    }
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 3);
}

/* README HK/Events: Seq going backwards is a simulation restart: counted, evented, frame published, new baseline */
/* Verifies: FSW-SIO-005 */
void Test_Rx_SequenceRestartCountedAndEvented(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len, Seqs[4] = {10, 11, 3, 4}, i;

    for (i = 0; i < 4; i++)
    {
        Len = GoodFrame(Buf, Seqs[i], 0.2 * Seqs[i]);
        SIO_UT_QueueFrame(Buf, Len);
    }
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0); /* 3 -> 4 is nominal against the new baseline */
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_SEQ_INF_EID), 1);
    UtAssert_True(strstr(SIO_UT_FindEvent(SIM_IO_RX_SEQ_INF_EID)->Text, "11 -> 3") != NULL, "event shows 11 -> 3");
    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 4);
    UtAssert_UINT32_EQ(SIM_IO_Data.LastRxSeq, 4);
}

/* README HK: the same Seq again is the simulation resending a frame it has no answer to (its start-up
 * hold): published again so the lock-step can engage, but neither a gap nor a restart */
/* Verifies: FSW-SIO-003, FSW-SIO-005 */
void Test_Rx_RepeatedSeqIsResend(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 7, 1.4);

    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_SEQ_INF_EID), 0);
    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 2);
}

/* A resend at the top of the sequence range is still a resend, not a gap */
/* Verifies: FSW-SIO-005 */
void Test_Rx_RepeatedSeqAtWrapIsResend(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 0xFFFFFFFFu, 1.0);

    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
}

/* README HK: the 32-bit Seq wrapping to 0 is a normal step, not a restart */
/* Verifies: FSW-SIO-005 */
void Test_Rx_SequenceWrapIsNominal(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 0xFFFFFFFFu, 1.0);

    SIO_UT_QueueFrame(Buf, Len);
    Len = GoodFrame(Buf, 0, 1.2);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
}

/* README HK: the first frame of a session sets the baseline whatever its Seq (no gap, no restart) */
/* Verifies: FSW-SIO-005 */
void Test_Rx_FirstFrameSetsBaseline(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 5000, 1.0);

    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
    UtAssert_True(SIM_IO_Data.HaveRxSeq, "baseline taken");
}

/* README Tasks: after a receive error the rx task closes, waits a second, reopens the socket and carries on */
void Test_Rx_SocketErrorReopensAndContinues(void)
{
    uint8  Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32 Len = GoodFrame(Buf, 1, 0.2);

    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_QueueRxError(OS_ERROR);
    Len = GoodFrame(Buf, 2, 0.4);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_SIM_STATE), 2);
    UtAssert_STUB_COUNT(OS_SocketOpen, 2);
    UtAssert_STUB_COUNT(OS_close, 1);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 1);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_READY_INF_EID), 2);
    UtAssert_UINT32_EQ(SIO_UT_NumDelays, 1);
    UtAssert_INT32_EQ(SIO_UT_Delays[0], 1000);
}

/* README Tasks: a socket that cannot be opened is retried every second, one event each time */
void Test_Rx_OpenFailureRetriedEverySecond(void)
{
    uint32 i;

    UT_SetDefaultReturnValue(UT_KEY(OS_SocketOpen), OS_ERROR);
    SIO_UT_MaxDelays = 3;
    SIO_UT_RunRxTask();

    UtAssert_STUB_COUNT(OS_SocketOpen, 3);
    UtAssert_STUB_COUNT(OS_SocketBind, 0);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 3);
    UtAssert_UINT32_EQ(SIO_UT_NumDelays, 3);
    for (i = 0; i < 3; i++)
        UtAssert_INT32_EQ(SIO_UT_Delays[i], 1000);
}

/* README Tasks: a failed bind closes the socket again and retries */
void Test_Rx_BindFailureClosesSocketAndRetries(void)
{
    UT_SetDefaultReturnValue(UT_KEY(OS_SocketBind), OS_ERROR);
    SIO_UT_MaxDelays = 2;
    SIO_UT_RunRxTask();

    UtAssert_STUB_COUNT(OS_SocketOpen, 2);
    UtAssert_STUB_COUNT(OS_close, 2);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 2);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RX_READY_INF_EID), 0);
}

/* README Tasks: the rx task installs a delete handler that closes its socket so it can be torn down */
void Test_Rx_DeleteHandlerClosesSocket(void)
{
    SIO_UT_RunRxTask();
    UtAssert_True(SIO_UT_Init.DeleteHandler != NULL, "delete handler installed");
    UtAssert_STUB_COUNT(OS_close, 0);
    SIO_UT_Init.DeleteHandler();
    UtAssert_STUB_COUNT(OS_close, 1);
}

/* ICD: the CRC is CRC-16/CCITT-FALSE: the standard check value for "123456789" is 0x29B1 */
/* Verifies: FSW-SIO-002 */
void Test_Icd_CrcMatchesCcittFalseCheckValue(void)
{
    UtAssert_UINT32_EQ(SIMLINK_Crc16((const uint8 *)"123456789", 9), 0x29B1);
    UtAssert_UINT32_EQ(SIMLINK_Crc16((const uint8 *)"", 0), 0xFFFF);
}

/* ================================================== transmit socket */

/* README Table: OpenTx resolves the configured host, opens a datagram socket and aims it at the configured port */
void Test_OpenTx_NumericHostReady(void)
{
    strcpy(SIM_IO_Data.Cfg.DestHost, "127.0.0.1");
    SIM_IO_Data.Cfg.DestPort = 6006;

    UtAssert_INT32_EQ(SIM_IO_OpenTx(), CFE_SUCCESS);
    UtAssert_True(SIM_IO_Data.TxReady, "TxReady");
    UtAssert_STUB_COUNT(OS_SocketOpen, 1);
    UtAssert_StrCmp(SIO_UT_Init.FromString, "127.0.0.1", "destination address");
    UtAssert_UINT32_EQ(SIO_UT_Init.NumPorts, 1);
    UtAssert_UINT32_EQ(SIO_UT_Init.Ports[0], 6006);
    UtAssert_UINT32_EQ(SIO_UT_NumEvents, 0);
}

/* README Table: a host name resolves through the system resolver (localhost) */
void Test_OpenTx_HostNameResolved(void)
{
    strcpy(SIM_IO_Data.Cfg.DestHost, "localhost");

    UtAssert_INT32_EQ(SIM_IO_OpenTx(), CFE_SUCCESS);
    UtAssert_StrCmp(SIO_UT_Init.FromString, "127.0.0.1", "localhost resolved to the loopback address");
    UtAssert_True(SIM_IO_Data.TxReady, "TxReady");
}

/* README intro: an unresolvable destination leaves TX disabled, with an event, rather than crashing */
/* Verifies: FSW-SIO-006 */
void Test_OpenTx_UnresolvableHostDisablesTx(void)
{
    SIM_IO_Data.TxReady = true;
    strcpy(SIM_IO_Data.Cfg.DestHost, "no-such-host.invalid");

    UtAssert_INT32_EQ(SIM_IO_OpenTx(), CFE_STATUS_EXTERNAL_RESOURCE_FAIL);
    UtAssert_True(!SIM_IO_Data.TxReady, "TxReady cleared");
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 1);
    UtAssert_STUB_COUNT(OS_SocketOpen, 0);
}

/* README: a transmit socket that cannot be opened leaves TX disabled, with an event */
void Test_OpenTx_SocketOpenFailureDisablesTx(void)
{
    strcpy(SIM_IO_Data.Cfg.DestHost, "127.0.0.1");
    UT_SetDefaultReturnValue(UT_KEY(OS_SocketOpen), OS_ERROR);

    UtAssert_INT32_EQ(SIM_IO_OpenTx(), CFE_STATUS_EXTERNAL_RESOURCE_FAIL);
    UtAssert_True(!SIM_IO_Data.TxReady, "TxReady false");
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 1);
}

/* An address the socket layer cannot take leaves TX disabled, with an event, and the socket closed */
/* Verifies: FSW-SIO-006 */
void Test_OpenTx_AddressConversionFailureDisablesTx(void)
{
    strcpy(SIM_IO_Data.Cfg.DestHost, "127.0.0.1");
    UT_SetDefaultReturnValue(UT_KEY(OS_SocketAddrFromString), OS_ERROR);

    UtAssert_INT32_EQ(SIM_IO_OpenTx(), CFE_STATUS_EXTERNAL_RESOURCE_FAIL);
    UtAssert_True(!SIM_IO_Data.TxReady, "TxReady false");
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 1);
    UtAssert_STUB_COUNT(OS_close, 1);
    UtAssert_STUB_COUNT(OS_SocketAddrSetPort, 0);
}

/* ============================================ THRUSTER_CMD framing */

static void ArmTx(uint32 LastSeq, double LastTime)
{
    SIM_IO_Data.TxReady         = true;
    SIM_IO_Data.LastRxSeq       = LastSeq;
    SIM_IO_Data.LastRxSimTime_s = LastTime;
    memset(&SIM_IO_Data.TxSocketId, 0x5A, sizeof(SIM_IO_Data.TxSocketId));
}

static void FillCmd(SIM_IO_ThrusterCmdMsg_t *Msg, uint32 Seq)
{
    uint32 i;

    memset(Msg, 0, sizeof(*Msg));
    Msg->Seq              = Seq;
    Msg->Cmd.NumThrusters = SIMLINK_NUM_THRUSTERS;
    Msg->Cmd.GncPhase     = 4;
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        Msg->Cmd.OnTime_s[i] = 0.011f * (float)i;
    Msg->Cmd.MechCmd = SIMLINK_MECH_CMD_RELEASE;
    Msg->Cmd.IsolMask = 0x0120;
}

/* ICD: THRUSTER_CMD frame is header | payload | trailer; sync "SLK2", v7, type 3, Seq and SimTime echoed,
 * on-times as sent by RCS, valid CRC, sent to the configured destination */
/* Verifies: FSW-SIO-004 */
void Test_Send_FrameMatchesIcd(void)
{
    SIM_IO_ThrusterCmdMsg_t Msg;
    SIMLINK_Header_t        Hdr;
    SIMLINK_Trailer_t       Trl;
    const SIO_UT_Sent_t    *S;

    ArmTx(42, 8.4);
    FillCmd(&Msg, 42);
    SIM_IO_SendThrusterCmd(&Msg);

    UtAssert_UINT32_EQ(SIO_UT_NumSent, 1);
    S = &SIO_UT_Sent[0];
    UtAssert_UINT32_EQ(S->Len, SIMLINK_THRUSTER_CMD_FRAME_BYTES);
    UtAssert_UINT32_EQ(S->Len, 108);
    UtAssert_MemCmp(S->Bytes, IcdSyncBytes, 4, "sync word is 'SLK2' on the wire");

    memcpy(&Hdr, S->Bytes, sizeof(Hdr));
    UtAssert_UINT32_EQ(Hdr.Sync, SIMLINK_SYNC_WORD);
    UtAssert_UINT32_EQ(Hdr.Version, 9);
    UtAssert_UINT32_EQ(Hdr.Type, SIMLINK_TYPE_THRUSTER_CMD);
    UtAssert_UINT32_EQ(Hdr.Seq, 42);
    UtAssert_UINT32_EQ(Hdr.Length, 108);
    UtAssert_DoubleCmpAbs(Hdr.SimTime_s, 8.4, 0.0, "SimTime_s echoed");

    UtAssert_MemCmp(S->Bytes + sizeof(Hdr), &Msg.Cmd, sizeof(Msg.Cmd), "payload is RCS's valve command");
    memcpy(&Trl, S->Bytes + S->Len - sizeof(Trl), sizeof(Trl));
    UtAssert_UINT32_EQ(Trl.Crc, SIMLINK_Crc16(S->Bytes, S->Len - 4));
    UtAssert_UINT32_EQ(Trl.Spare, 0);

    UtAssert_MemCmp(&S->Socket, &SIM_IO_Data.TxSocketId, sizeof(S->Socket), "sent on the tx socket");
    UtAssert_True(S->Addr == &SIM_IO_Data.TxAddr, "sent to the configured destination address");
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxStaleSeq, 0);
}

/* ICD sequence accounting: an answer to an older cycle is still sent but counted stale, with SimTime 0 */
/* Verifies: FSW-SIO-005, FSW-SIO-004 */
void Test_Send_StaleAnswerCountedButStillSent(void)
{
    SIM_IO_ThrusterCmdMsg_t Msg;
    SIMLINK_Header_t        Hdr;

    ArmTx(42, 8.4);
    FillCmd(&Msg, 41);
    SIM_IO_SendThrusterCmd(&Msg);

    UtAssert_UINT32_EQ(SIO_UT_NumSent, 1);
    memcpy(&Hdr, SIO_UT_Sent[0].Bytes, sizeof(Hdr));
    UtAssert_UINT32_EQ(Hdr.Seq, 41);
    UtAssert_DoubleCmpAbs(Hdr.SimTime_s, 0.0, 0.0, "no sim time is claimed for a cycle that is no longer current");
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxStaleSeq, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 1);
}

/* README intro: with no usable tx socket the command is not sent and the error is counted */
/* Verifies: FSW-SIO-005 */
void Test_Send_TxNotReadyCountsErrorAndSendsNothing(void)
{
    SIM_IO_ThrusterCmdMsg_t Msg;

    ArmTx(1, 0.2);
    SIM_IO_Data.TxReady = false;
    FillCmd(&Msg, 1);
    SIM_IO_SendThrusterCmd(&Msg);

    UtAssert_UINT32_EQ(SIO_UT_NumSent, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 0);
}

/* README Events: a socket send error is counted and reported (SIM_IO_TX_ERR_EID) */
void Test_Send_SocketErrorCountedAndReported(void)
{
    SIM_IO_ThrusterCmdMsg_t Msg;
    const SIO_UT_Event_t   *E;

    ArmTx(1, 0.2);
    FillCmd(&Msg, 1);
    SIO_UT_SendResult = OS_ERROR;
    SIM_IO_SendThrusterCmd(&Msg);

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 0);
    E = SIO_UT_FindEvent(SIM_IO_TX_ERR_EID);
    UtAssert_True(E != NULL, "tx error event");
    if (E != NULL)
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_ERROR);
}

/* README Events: a short send (fewer bytes than the frame) is also an error */
void Test_Send_ShortSendIsAnError(void)
{
    SIM_IO_ThrusterCmdMsg_t Msg;

    ArmTx(1, 0.2);
    FillCmd(&Msg, 1);
    SIO_UT_SendResult = 50;
    SIM_IO_SendThrusterCmd(&Msg);

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 0);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TX_ERR_EID), 1);
}

#define T(fn) UtTest_Add(Test_##fn, SIO_UT_Setup, SIO_UT_Teardown, #fn)

void UtTest_Setup(void)
{
    T(Rx_ValidFramePublishedWithSeq);
    T(Rx_BindsConfiguredPortAndReportsReady);
    T(Rx_EachValidFramePublishedExactlyOnce);
    T(Rx_UpdatesLastRxSeqAndSimTime);
    T(Rx_BadSyncWordRejected);
    T(Rx_WrongVersionRejected);
    T(Rx_WrongTypeRejected);
    T(Rx_HeaderLengthMismatchRejected);
    T(Rx_ShortDatagramRejected);
    T(Rx_LongDatagramRejected);
    T(Rx_EmptyDatagramRejected);
    T(Rx_BadCrcRejectedAndCountedSeparately);
    T(Rx_CorruptTrailerCrcRejected);
    T(Rx_BadFramesReportedOncePerRunButAllCounted);
    T(Rx_RejectedFrameLeavesLastGoodUntouched);
    T(Rx_SequenceGapCounted);
    T(Rx_SequenceRestartCountedAndEvented);
    T(Rx_RepeatedSeqIsResend);
    T(Rx_RepeatedSeqAtWrapIsResend);
    T(Rx_SequenceWrapIsNominal);
    T(Rx_FirstFrameSetsBaseline);
    T(Rx_SocketErrorReopensAndContinues);
    T(Rx_OpenFailureRetriedEverySecond);
    T(Rx_BindFailureClosesSocketAndRetries);
    T(Rx_DeleteHandlerClosesSocket);
    T(Icd_CrcMatchesCcittFalseCheckValue);
    T(OpenTx_NumericHostReady);
    T(OpenTx_HostNameResolved);
    T(OpenTx_UnresolvableHostDisablesTx);
    T(OpenTx_SocketOpenFailureDisablesTx);
    T(OpenTx_AddressConversionFailureDisablesTx);
    T(Send_FrameMatchesIcd);
    T(Send_StaleAnswerCountedButStillSent);
    T(Send_TxNotReadyCountsErrorAndSendsNothing);
    T(Send_SocketErrorCountedAndReported);
    T(Send_ShortSendIsAnError);
}
