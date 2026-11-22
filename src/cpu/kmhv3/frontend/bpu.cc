#include "cpu/kmhv3/frontend/bpu.hh"

namespace gem5::kmhv3 {

BPU::BPU() {
    for (size_t t = 0; t < TageTableCount; ++t) {
        tage_tables[t].resize(256);
    }
    reset(true);
}

void BPU::reset(bool rst) {
    in_reset = rst;
    if (rst) {
        reset_scan_idx = 0;
        ghr = 0;
        ras_commit_sp = 0;
        ras_tosw = 0;
        ras_tosr = RasSpecQueueSize - 1;
        ras_bos = 0;
        for (auto& bank : btb_banks) {
            bank.reset();
        }
        ubtb_entries.fill(MicroBTBEntry{});
        for (size_t i = 0; i < MicroBTBEntries; ++i) ubtb_lru[i] = static_cast<uint8_t>(i);
        for (auto& ab : mbtb_lru) {
            for (auto& st : ab) {
                st = {0, 1, 2, 3};
            }
        }
        for (auto& tbl : tage_tables) {
            for (auto& ent : tbl) {
                ent = TageEntry{};
            }
        }
        ras_commit_stack.fill(0);
        ras_spec_queue.fill(0);
        ras_spec_nos.fill(0);

        // 1:1 RTL BPU reset
        fallThrough.reset();
        phr.reset();
        commonHR.reset();
        ras.reset();
        uras.reset();
        ubtb.reset();
        abtb.reset();
        utage.reset();
        mbtb.reset();
        tage.reset();
        sc.reset();
        ittage.reset();
        ctrlDelay.reset();

        reset_d1_q = true;
        reset_d2_q = true;
        sramResetDone_q = sramResetDone_d = false;

        s1_valid_q = s1_valid_d = false;
        s2_valid_q = s2_valid_d = false;
        s3_valid_q = s3_valid_d = false;

        s0_startPcReg_q = s0_startPcReg_d = 0;
        s1_startPc_q = s1_startPc_d = 0;
        s2_startPc_q = s2_startPc_d = 0;
        s3_startPc_q = s3_startPc_d = 0;

        s2_abtbMeta_q = s2_abtbMeta_d = {};
        s3_abtbMeta_q = s3_abtbMeta_d = {};
        s2_utageMeta_q = s2_utageMeta_d = {};
        s3_utageMeta_q = s3_utageMeta_d = {};

        s2_s1Pred_q = s2_s1Pred_d = {};
        s3_s1Pred_q = s3_s1Pred_d = {};
        s2_fallThrough_q = s2_fallThrough_d = {};
        s3_fallThrough_q = s3_fallThrough_d = {};
        s2_phrMeta_q = s2_phrMeta_d = {};
        s3_phrMeta_q = s3_phrMeta_d = {};
        s2_ftqPtr_q = s2_ftqPtr_d = {};
        s3_ftqPtr_q = s3_ftqPtr_d = {};

        s3_mbtbResult_q = s3_mbtbResult_d = {};
        s3_tagePred_q = s3_tagePred_d = {};
        s3_scUsed_q = s3_scUsed_d = {};
        s3_scTaken_q = s3_scTaken_d = {};
        s3_jumpTaken_q = s3_jumpTaken_d = {};
        s3_isBr_q = s3_isBr_d = {};
        s3_mbtbMeta_q = s3_mbtbMeta_d = {};
        s3_tageMeta_q = s3_tageMeta_d = {};

        cur_pred_valid = false;
        cur_pred_bits = {};
        cur_s3_ftq_ptr = {};
        cur_meta_valid = false;
        cur_redir_meta = {};
        cur_resolve_meta = {};
        cur_commit_meta = {};
        cur_train_ready = true;
        cur_topdown = {};
    }
}

void BPU::evalPipeline(uint64_t reset_vector_byte,
                       const BpuCtrlState& ctrl_in,
                       bool pred_ready,
                       const FtqPtr& bpu_ptr,
                       bool redirect_valid,
                       const BpuRedirectBundle& redirect_bits,
                       bool train_valid,
                       const BpuTrainBundle& train_bits,
                       bool commit_valid,
                       const BpuCommitBundle& commit_bits) noexcept {
    resetVector_in = maskGuardedPc(reset_vector_byte);
    const BpuCtrlState& ctrl = ctrlDelay.evalComb(ctrl_in);

    bool allSramResetDone = (reset_scan_idx >= BpuResetCycles);
    sramResetDone_d = sramResetDone_q || allSramResetDone;

    // -------------------------------------------------------------------------
    // 1. S3 Prediction & Override (purely from _q registers)
    // -------------------------------------------------------------------------
    bool s3_fire = s3_valid_q;
    ittage.evalOutputs(ctrl.ittageEnable, s3_fire);
    uint64_t ras_topRet = maskGuardedPc(ras.topRetAddr());

    std::array<bool, 8> s3_takenMask{};
    bool s3_taken = false;
    for (size_t i = 0; i < 8; ++i) {
        bool useTage = s3_tagePred_q[i].valid;
        bool tageTk  = s3_tagePred_q[i].bits;
        bool useSc   = s3_scUsed_q[i];
        bool scTk    = s3_scTaken_q[i];
        bool condTk  = useSc ? scTk : (useTage ? tageTk : s3_mbtbResult_q[i].bits.taken);
        s3_takenMask[i] = s3_jumpTaken_q[i] || (s3_isBr_q[i] && condTk);
        s3_taken |= s3_takenMask[i];
    }

    // CompareMatrix.getLeastElementOH(s3_takenMask) over s3_mbtbResult_q[i].bits.cfiPosition
    uint8_t s3_firstTakenOH = 0;
    size_t s3_firstIdx = 0;
    if (s3_taken) {
        uint8_t bestPos = 0xffu;
        for (size_t i = 0; i < 8; ++i) {
            if (s3_takenMask[i] && s3_mbtbResult_q[i].bits.cfiPosition <= bestPos) {
                bestPos     = s3_mbtbResult_q[i].bits.cfiPosition;
                s3_firstIdx = i;
            }
        }
        s3_firstTakenOH = static_cast<uint8_t>(1u << s3_firstIdx);
    }

    Valid<BpuPred> s3_firstTakenBr = s3_taken ? s3_mbtbResult_q[s3_firstIdx] : Valid<BpuPred>{};
    bool s3_useRas    = s3_firstTakenBr.bits.attribute.isReturn();
    bool s3_useIttage = s3_firstTakenBr.bits.attribute.needIttage() && ittage.predHit();

    BpuPred s3_pred = s3_taken ? s3_firstTakenBr.bits : s3_fallThrough_q;
    s3_pred.taken   = s3_taken;
    if (s3_taken && s3_useRas)         s3_pred.target = ras_topRet;
    else if (s3_taken && s3_useIttage) s3_pred.target = ittage.predTarget();
    else if (s3_taken)                 s3_pred.target = s3_firstTakenBr.bits.target;
    else                               s3_pred.target = s3_fallThrough_q.target;

    bool takenDiff  = (s3_taken != s3_s1Pred_q.taken);
    bool cfiPosDiff = s3_taken && (s3_firstTakenBr.bits.cfiPosition != s3_s1Pred_q.cfiPosition);
    bool attrDiff   = s3_taken && !(s3_firstTakenBr.bits.attribute == s3_s1Pred_q.attribute);
    bool targetDiff = false;
    if (s3_taken && s3_useRas)         targetDiff = (ras_topRet != s3_s1Pred_q.target);
    else if (s3_taken && s3_useIttage) targetDiff = (ittage.predTarget() != s3_s1Pred_q.target);
    else if (s3_taken)                 targetDiff = (s3_firstTakenBr.bits.target != s3_s1Pred_q.target);

    bool s3_override = s3_valid_q && (takenDiff || cfiPosDiff || attrDiff || targetDiff);

    // -------------------------------------------------------------------------
    // 2. Stage Pipeline Control (S0..S3 fire, ready, flush, stall)
    // -------------------------------------------------------------------------
    bool s3_flush = redirect_valid;
    bool s2_flush = s3_flush || s3_override;
    bool s1_flush = s2_flush;

    bool s3_ready = s3_fire || !s3_valid_q;
    bool s2_fire  = s2_valid_q && s3_ready;
    bool s2_ready = s2_fire || !s2_valid_q;
    bool s1_fire  = s1_valid_q && s2_ready && pred_ready;
    bool s1_ready = s1_fire || !s1_valid_q || s1_flush;
    bool s0_fire  = s1_ready && sramResetDone_q;
    bool s0_stall = !(s1_valid_q || s3_override || redirect_valid);

    s1_valid_d = s1_valid_q;
    if (s0_fire)       s1_valid_d = true;
    else if (s1_flush) s1_valid_d = false;
    else if (s1_fire)  s1_valid_d = false;

    s2_valid_d = s2_valid_q;
    if (s2_flush)      s2_valid_d = false;
    else if (s1_fire)  s2_valid_d = !s1_flush;
    else if (s2_fire)  s2_valid_d = false;

    s3_valid_d = s3_valid_q;
    if (s3_flush)      s3_valid_d = false;
    else if (s2_fire)  s3_valid_d = !s2_flush;
    else if (s3_fire)  s3_valid_d = false;

    // -------------------------------------------------------------------------
    // 3. S1 Prediction Selection (purely from _q registers)
    // -------------------------------------------------------------------------
    fallThrough.eval(0, BpuStageCtrl{});
    const BpuPred& ftPred = fallThrough.prediction();

    ubtb.evalS1Pred(ctrl.ubtbEnable);
    abtb.evalOutputs();

    BpuPred s1_ubtbPred = ubtb.prediction().bits;
    if (s1_ubtbPred.attribute.isReturn() && uras.isCanUse()) {
        s1_ubtbPred.target = maskGuardedPc(uras.retTarget());
    }

    const auto& abtbPreds = abtb.prediction();
    const auto& abtbPos   = abtb.abtbResultPos();
    const auto& abtbJump  = abtb.jumpValidVec();
    const auto& abtbCond  = abtb.condValidVec();
    const auto& utHit     = utage.hitVec();
    const auto& utTk      = utage.takenVec();

    std::array<bool, 4> s1_abtbTakenMask{};
    bool s1_anyAbtbTaken = false;
    bool s1_abtbValid    = false;
    for (size_t i = 0; i < 4; ++i) {
        s1_abtbValid |= abtbPreds[i].valid;
        bool condTk = utHit[i] ? utTk[i] : abtbPreds[i].bits.taken;
        s1_abtbTakenMask[i] = abtbJump[i] || (abtbCond[i] && condTk);
        s1_anyAbtbTaken |= s1_abtbTakenMask[i];
    }

    BpuPred s1_abtbFirst{};
    if (s1_anyAbtbTaken) {
        uint8_t bestPos = 0xffu;
        size_t bestIdx  = 0;
        for (size_t i = 0; i < 4; ++i) {
            if (s1_abtbTakenMask[i] && abtbPos[i] <= bestPos) {
                bestPos = abtbPos[i];
                bestIdx = i;
            }
        }
        s1_abtbFirst = abtbPreds[bestIdx].bits;
    }

    BpuPred s1_abtbRes = s1_abtbFirst;
    s1_abtbRes.taken   = s1_anyAbtbTaken;
    if (s1_abtbFirst.attribute.isReturn() && uras.isCanUse()) {
        s1_abtbRes.target = maskGuardedPc(uras.retTarget());
    }

    BpuPred s1_pred = s1_abtbValid
        ? (s1_abtbRes.taken ? s1_abtbRes : ftPred)
        : (s1_ubtbPred.taken ? s1_ubtbPred : ftPred);

    MicroTageMetaBundle s1_utageMeta = utage.s1Meta(abtb.abtbResult());

    // -------------------------------------------------------------------------
    // 4. S0 StartPc Selection & S2 Outputs
    // -------------------------------------------------------------------------
    uint64_t s0_startPc = s0_startPcReg_q;
    if (redirect_valid)   s0_startPc = maskGuardedPc(redirect_bits.target);
    else if (s3_override) s0_startPc = maskGuardedPc(s3_pred.target);
    else if (s1_valid_q)  s0_startPc = maskGuardedPc(s1_pred.target);

    if (reset_d2_q && !in_reset) {
        s0_startPcReg_d = resetVector_in;
    } else if (!s0_stall) {
        s0_startPcReg_d = s0_startPc;
    } else {
        s0_startPcReg_d = s0_startPcReg_q;
    }

    s1_startPc_d = s0_fire ? s0_startPc   : s1_startPc_q;
    s2_startPc_d = s1_fire ? s1_startPc_q : s2_startPc_q;
    s3_startPc_d = s2_fire ? s2_startPc_q : s3_startPc_q;

    mbtb.evalOutputs();
    tage.evalOutputs(mbtb.result(), mbtb.meta());
    sc.evalOutputs(mbtb.result(), tage.toScCtrs());

    // -------------------------------------------------------------------------
    // 5. Train Ready & StageCtrl
    // -------------------------------------------------------------------------
    bool tageReady  = tage.evalTrainReady(ctrl.tageEnable, s0_fire, s0_startPc, train_bits);
    bool scReady    = sc.evalTrainReady(ctrl.scEnable, s0_fire, s0_startPc, train_bits);
    cur_train_ready = tageReady && scReady;

    bool t0_fire = train_valid && cur_train_ready;
    BpuStageCtrl stageCtrl{s0_fire, s1_fire, s2_fire, s3_fire, t0_fire};

    // -------------------------------------------------------------------------
    // 6. History & Subpredictor Next-State Evaluation
    // -------------------------------------------------------------------------
    phr.evalTrainPhr(train_bits.meta.phr);
    phr.eval(s0_stall, stageCtrl,
             redirect_valid, redirect_bits,
             s3_override, s3_phrMeta_q, s3_pred, maskPc(s3_startPc_q),
             s1_fire, maskPc(s1_startPc_q), s1_pred);

    const auto& mbtbRes = mbtb.result();
    uint8_t s2_condHitMask = 0;
    std::array<uint8_t, 8> s2_positions{};
    std::array<uint64_t, 8> s2_targets{};
    std::array<bool, 8> s2_jumpTaken{};
    std::array<bool, 8> s2_isBr{};
    std::array<BranchAttribute, 8> s3_attrs{};
    for (size_t i = 0; i < 8; ++i) {
        bool isCond = mbtbRes[i].valid && mbtbRes[i].bits.attribute.isConditional();
        if (isCond) s2_condHitMask |= static_cast<uint8_t>(1u << i);
        s2_positions[i] = mbtbRes[i].bits.cfiPosition;
        s2_targets[i]   = maskPc(mbtbRes[i].bits.target);
        s2_jumpTaken[i] = mbtbRes[i].valid &&
                          (mbtbRes[i].bits.attribute.isDirect() || mbtbRes[i].bits.attribute.isIndirect());
        s2_isBr[i]      = isCond;
        s3_attrs[i]     = s3_mbtbResult_q[i].bits.attribute;
    }

    commonHR.eval(stageCtrl,
                  maskPc(s1_startPc_q), s1_pred,
                  maskPc(s2_startPc_q), s2_condHitMask, s2_positions, s2_targets,
                  maskPc(s3_startPc_q), s3_pred, s3_taken, s3_override,
                  s3_firstTakenOH, s3_firstTakenBr.bits, s3_attrs,
                  redirect_valid, redirect_bits);

    BpuFastTrain fastTrain{};
    fastTrain.valid                  = s3_valid_q;
    fastTrain.startPc                = maskPc(s3_startPc_q);
    fastTrain.branch.cfiPosition     = s3_pred.cfiPosition;
    fastTrain.branch.taken           = s3_pred.taken;
    fastTrain.branch.attribute       = s3_pred.attribute;
    fastTrain.branch.target          = maskPc(s3_pred.target);
    fastTrain.branch.mispredict      = s3_override;
    fastTrain.abtbMeta               = s3_abtbMeta_q;
    fastTrain.utageMeta              = s3_utageMeta_q;

    Valid<BranchInfoBundle> trainMispred{};
    for (size_t i = 0; i < 8; ++i) {
        if (train_bits.branches[i].valid && train_bits.branches[i].bits.mispredict) {
            trainMispred = train_bits.branches[i];
            break;
        }
    }

    bool sramDone128 = (reset_scan_idx >= 128);
    bool sramDone256 = (reset_scan_idx >= 256);
    bool sramDone512 = (reset_scan_idx >= 512);

    fallThrough.eval(s0_startPc, stageCtrl);
    // Match Bpu.scala:216,221,229 & Ras.scala / MicroRas.scala:
    // both ras.specIn.startPc and uras.overrideData.startPc are 51-bit GuardedPc (not .unGuard).
    ras.eval(s3_fire, maskGuardedPc(s3_startPc_q), s3_pred.attribute, s3_pred.cfiPosition,
             redirect_valid, redirect_bits, commit_valid, commit_bits);
    uras.eval(stageCtrl, maskGuardedPc(s1_startPc_q), s1_pred.cfiPosition, s1_pred.attribute,
              redirect_valid, s3_override, maskGuardedPc(s3_startPc_q), s3_pred.cfiPosition, s3_pred.attribute,
              ras.topRetAddr());
    ubtb.evalS0AndTrain(ctrl.ubtbEnable, s0_startPc, stageCtrl, fastTrain, train_bits, trainMispred);
    abtb.evalFull(ctrl.abtbEnable, sramDone128, s0_startPc, stageCtrl,
                  redirect_valid, s3_override, phr.oldFoldedPhr(), fastTrain);
    utage.evalFull(true, s0_startPc, stageCtrl,
                   abtb.getAbtbPos(s3_override), s3_override, redirect_valid,
                   phr.oldFoldedPhr(), phr.s1FoldedPhr(), phr.s3FoldedPhr(),
                   maskPc(s1_pred.target), maskPc(s3_pred.target), fastTrain);
    mbtb.evalFull(ctrl.mbtbEnable, sramDone256, s0_startPc, stageCtrl, train_bits, trainMispred);
    tage.evalFull(ctrl.tageEnable, sramDone512, stageCtrl, s0_startPc, mbtb.s1Positions(),
                  phr.s0FoldedPhr(), phr.trainFoldedPhr(), train_bits);

    const auto& chr0 = commonHR.s0CommonHR();
    CommonHRResolveMeta s0ChrMeta{chr0.valid, chr0.ghr, chr0.bw, commonHR.s0Imli()};
    sc.evalFull(ctrl.scEnable, sramDone128, stageCtrl, s0_startPc, tage.toScCtrs(),
                phr.s0FoldedPhr(), commonHR.s0Imli(), s0ChrMeta,
                phr.trainFoldedPhr(), train_bits);
    ittage.evalFull(ctrl.ittageEnable, sramDone128, stageCtrl, s0_startPc,
                    phr.s1FoldedPhr(), phr.trainFoldedPhr(), train_bits);

    // -------------------------------------------------------------------------
    // 7. Inter-stage Pipeline Register Next Values & Outputs to FTQ
    // -------------------------------------------------------------------------
    MicroTageMetaBundle s2_realUtageMeta = s2_utageMeta_q;
    for (size_t i = 0; i < 4; ++i) {
        s2_realUtageMeta.abtbResult[i].valid =
            s2_utageMeta_q.abtbResult[i].valid &&
            (s2_utageMeta_q.abtbResult[i].cfiPosition <= s2_s1Pred_q.cfiPosition);
    }

    if (s1_fire) {
        s2_abtbMeta_d    = abtb.meta();
        s2_utageMeta_d   = s1_utageMeta;
        s2_s1Pred_d      = s1_pred;
        s2_fallThrough_d = ftPred;
        s2_phrMeta_d     = phr.s1PhrMeta();
        s2_ftqPtr_d      = bpu_ptr;
    } else {
        s2_abtbMeta_d    = s2_abtbMeta_q;
        s2_utageMeta_d   = s2_utageMeta_q;
        s2_s1Pred_d      = s2_s1Pred_q;
        s2_fallThrough_d = s2_fallThrough_q;
        s2_phrMeta_d     = s2_phrMeta_q;
        s2_ftqPtr_d      = s2_ftqPtr_q;
    }

    if (s2_fire) {
        s3_abtbMeta_d    = s2_abtbMeta_q;
        s3_utageMeta_d   = s2_realUtageMeta;
        s3_s1Pred_d      = s2_s1Pred_q;
        s3_fallThrough_d = s2_fallThrough_q;
        s3_phrMeta_d     = s2_phrMeta_q;
        s3_ftqPtr_d      = s2_ftqPtr_q;
        s3_mbtbResult_d  = mbtbRes;
        s3_tagePred_d    = tage.predTaken();
        s3_scUsed_d      = sc.scUsed();
        s3_scTaken_d     = sc.scTakenMask();
        s3_jumpTaken_d   = s2_jumpTaken;
        s3_isBr_d        = s2_isBr;
        s3_mbtbMeta_d    = mbtb.meta();
        s3_tageMeta_d    = tage.meta();
    } else {
        s3_abtbMeta_d    = s3_abtbMeta_q;
        s3_utageMeta_d   = s3_utageMeta_q;
        s3_s1Pred_d      = s3_s1Pred_q;
        s3_fallThrough_d = s3_fallThrough_q;
        s3_phrMeta_d     = s3_phrMeta_q;
        s3_ftqPtr_d      = s3_ftqPtr_q;
        s3_mbtbResult_d  = s3_mbtbResult_q;
        s3_tagePred_d    = s3_tagePred_q;
        s3_scUsed_d      = s3_scUsed_q;
        s3_scTaken_d     = s3_scTaken_q;
        s3_jumpTaken_d   = s3_jumpTaken_q;
        s3_isBr_d        = s3_isBr_q;
        s3_mbtbMeta_d    = s3_mbtbMeta_q;
        s3_tageMeta_d    = s3_tageMeta_q;
    }

    // Build S3 metadata bundles
    CommonHRResolveMeta chrRes = commonHR.s3ResolveMeta();
    CommonHRRedirectMeta chrRedir{};
    chrRedir.ghr     = chrRes.ghr;
    chrRedir.bw      = chrRes.bw;
    chrRedir.imli    = chrRes.imli;
    chrRedir.hitMask = commonHR.s3DedupHitMask();
    for (size_t i = 0; i < 8; ++i) {
        chrRedir.attribute[i] = s3_mbtbResult_q[i].bits.attribute;
        chrRedir.position[i]  = s3_mbtbResult_q[i].bits.cfiPosition;
    }

    cur_redir_meta.phr          = s3_phrMeta_q;
    cur_redir_meta.commonHRMeta = chrRedir;
    cur_redir_meta.ras          = ras.redirectMeta();

    cur_resolve_meta.mbtb     = s3_mbtbMeta_q;
    cur_resolve_meta.tage     = s3_tageMeta_q;
    cur_resolve_meta.sc       = sc.meta();
    cur_resolve_meta.commonHR = chrRes;
    cur_resolve_meta.ittage   = ittage.meta();
    cur_resolve_meta.phr      = s3_phrMeta_q;
    cur_resolve_meta.utage    = s3_utageMeta_q;

    cur_commit_meta.ras = ras.commitMeta();

    cur_pred_valid = (s1_valid_q && s2_ready) || s3_override;
    if (s3_override) {
        cur_pred_bits.startPc     = maskGuardedPc(s3_startPc_q);
        cur_pred_bits.target      = maskGuardedPc(s3_pred.target);
        cur_pred_bits.taken       = s3_pred.taken;
        cur_pred_bits.endPosition = s3_pred.cfiPosition;
    } else {
        cur_pred_bits.startPc     = maskGuardedPc(s1_startPc_q);
        cur_pred_bits.target      = maskGuardedPc(s1_pred.target);
        cur_pred_bits.taken       = s1_pred.taken;
        cur_pred_bits.endPosition = s1_pred.cfiPosition;
    }
    cur_pred_bits.s3Override = s3_override;

    cur_s3_ftq_ptr = s3_ftqPtr_q;
    cur_meta_valid = s3_valid_q;
    cur_topdown    = FrontendTopDownBundle{};
}

void BPU::posedgeWithReset(bool rst, uint64_t reset_vector_byte) noexcept {
    in_reset       = rst;
    resetVector_in = maskGuardedPc(reset_vector_byte);

    if (rst) {
        reset(true);
        return;
    }

    if (reset_d2_q) {
        s0_startPcReg_d = resetVector_in;
    }

    reset_d2_q = reset_d1_q;
    reset_d1_q = false;

    if (reset_scan_idx < BpuResetCycles) {
        ++reset_scan_idx;
    }
    for (auto& bank : btb_banks) {
        bank.posedge(false, 0, 0, {});
    }

    ctrlDelay.posedge();
    sramResetDone_q = sramResetDone_d;

    s1_valid_q = s1_valid_d;
    s2_valid_q = s2_valid_d;
    s3_valid_q = s3_valid_d;

    s0_startPcReg_q = s0_startPcReg_d;
    s1_startPc_q    = s1_startPc_d;
    s2_startPc_q    = s2_startPc_d;
    s3_startPc_q    = s3_startPc_d;

    s2_abtbMeta_q    = s2_abtbMeta_d;
    s3_abtbMeta_q    = s3_abtbMeta_d;
    s2_utageMeta_q   = s2_utageMeta_d;
    s3_utageMeta_q   = s3_utageMeta_d;
    s2_s1Pred_q      = s2_s1Pred_d;
    s3_s1Pred_q      = s3_s1Pred_d;
    s2_fallThrough_q = s2_fallThrough_d;
    s3_fallThrough_q = s3_fallThrough_d;
    s2_phrMeta_q     = s2_phrMeta_d;
    s3_phrMeta_q     = s3_phrMeta_d;
    s2_ftqPtr_q      = s2_ftqPtr_d;
    s3_ftqPtr_q      = s3_ftqPtr_d;

    s3_mbtbResult_q = s3_mbtbResult_d;
    s3_tagePred_q   = s3_tagePred_d;
    s3_scUsed_q     = s3_scUsed_d;
    s3_scTaken_q    = s3_scTaken_d;
    s3_jumpTaken_q  = s3_jumpTaken_d;
    s3_isBr_q       = s3_isBr_d;
    s3_mbtbMeta_q   = s3_mbtbMeta_d;
    s3_tageMeta_q   = s3_tageMeta_d;

    fallThrough.posedge();
    phr.posedge();
    commonHR.posedge();
    ras.posedge();
    uras.posedge();
    ubtb.posedge();
    abtb.posedge();
    utage.posedge();
    mbtb.posedge();
    tage.posedge();
    sc.posedge();
    ittage.posedge();
}

void BPU::evalComb() {
    // Driven via Frontend::evalComb() -> evalPipeline()
}

void BPU::posedge() {
    if (in_reset) return;
    posedgeWithReset(false, resetVector_in);
}

// =============================================================================
// Legacy standalone BPU API (preserved for top/kmhv3_cpu.cc compatibility)
// =============================================================================
BPU::BranchPrediction BPU::predict(uint64_t pc) {
    BranchPrediction pred{};
    if (in_reset) return pred;

    size_t align_bank = (pc >> 5) & 1;
    size_t internal_bank = (pc >> 6) & 3;
    size_t bank_idx = align_bank * MainBTBInternalBanks + internal_bank;
    size_t set_idx = (pc >> 8) % MainBTBSets;
    uint64_t tag = (pc >> 16) & 0xFFFFULL;
    uint8_t pos = static_cast<uint8_t>((pc >> 1) & 0xF);
    bool btb_hit = false;
    bool btb_is_jal = false;

    for (size_t w = 0; w < MainBTBWays; ++w) {
        const auto& ent = btb_banks[bank_idx].directRead(set_idx, w);
        if (ent.valid && ent.tag == tag && ent.position == pos) {
            pred.target = ent.target;
            if (ent.is_ret) {
                uint64_t top_ret = peekRAS();
                if (top_ret != 0) pred.target = top_ret;
                pred.is_ret = true;
            }
            pred.taken = ent.is_jal || (ent.ctr >= 0);
            btb_hit = true;
            btb_is_jal = ent.is_jal;
            break;
        }
    }

    bool tage_pred_taken = false;
    uint32_t ttag = static_cast<uint32_t>((pc >> 1) ^ (ghr & 0xFFFF));
    for (int t = static_cast<int>(TageTableCount) - 1; t >= 0; --t) {
        size_t hist_len = TageHistLengths[t];
        uint64_t folded_ghr = (ghr ^ (ghr >> hist_len)) & 0xFF;
        size_t idx = ((pc >> 1) ^ folded_ghr) % 256;
        const auto& ent = tage_tables[t][idx];
        if (ent.tag == ttag && ent.ctr != 0) {
            tage_pred_taken = (ent.ctr > 0);
            pred.tage_table_hit = static_cast<uint8_t>(t + 1);
            break;
        }
    }

    if (btb_hit) {
        if (!btb_is_jal && pred.tage_table_hit > 0) {
            pred.taken = tage_pred_taken;
        }
    } else {
        pred.taken = false;
        pred.target = 0;
    }

    pred.pc = pc;
    return pred;
}

BPU::BranchPrediction BPU::predictUbtb(uint64_t start_pc) {
    BranchPrediction pred{};
    if (in_reset) return pred;
    uint32_t tag = static_cast<uint32_t>((start_pc >> 1) & 0x3FFFFFULL);
    for (size_t i = 0; i < MicroBTBEntries; ++i) {
        const auto& ent = ubtb_entries[i];
        if (ent.useful_cnt > 0 && ent.tag == tag && ent.cfi_pc >= start_pc) {
            pred.taken = true;
            pred.pc = ent.cfi_pc;
            pred.target = ent.target;
            size_t pos_idx = 0;
            for (size_t k = 0; k < MicroBTBEntries; ++k) {
                if (ubtb_lru[k] == i) { pos_idx = k; break; }
            }
            for (size_t k = pos_idx; k > 0; --k) ubtb_lru[k] = ubtb_lru[k - 1];
            ubtb_lru[0] = static_cast<uint8_t>(i);
            return pred;
        }
    }
    return pred;
}

void BPU::updateUbtb(uint64_t start_pc, bool taken, uint64_t cfi_pc, uint64_t target) {
    if (in_reset || start_pc == 0) return;
    uint32_t tag = static_cast<uint32_t>((start_pc >> 1) & 0x3FFFFFULL);
    auto touch_ubtb_lru = [&](uint8_t idx) {
        size_t pos_idx = 0;
        for (size_t k = 0; k < MicroBTBEntries; ++k) {
            if (ubtb_lru[k] == idx) { pos_idx = k; break; }
        }
        for (size_t k = pos_idx; k > 0; --k) ubtb_lru[k] = ubtb_lru[k - 1];
        ubtb_lru[0] = idx;
    };

    for (size_t i = 0; i < MicroBTBEntries; ++i) {
        auto& ent = ubtb_entries[i];
        if (ent.useful_cnt > 0 && ent.tag == tag) {
            bool same = (ent.cfi_pc == cfi_pc && ent.target == target);
            if (same && taken) {
                if (ent.useful_cnt < 3) ent.useful_cnt++;
            } else {
                if (ent.useful_cnt > 0) ent.useful_cnt--;
            }
            touch_ubtb_lru(static_cast<uint8_t>(i));
            return;
        }
    }

    if (taken) {
        uint8_t victim = ubtb_lru[MicroBTBEntries - 1];
        for (size_t i = 0; i < MicroBTBEntries; ++i) {
            if (ubtb_entries[i].useful_cnt == 0) {
                victim = static_cast<uint8_t>(i);
                break;
            }
        }
        ubtb_entries[victim].tag = tag;
        ubtb_entries[victim].cfi_pc = cfi_pc;
        ubtb_entries[victim].target = target;
        ubtb_entries[victim].useful_cnt = 3;
        touch_ubtb_lru(victim);
    }
}

uint8_t BPU::evalRedirectS3Penalty(uint64_t target_pc) {
    if (in_reset) return 0;
    auto s1 = predictUbtb(target_pc);
    auto s3 = predictBlock(target_pc);
    bool s3_ovr = (s3.taken != s1.taken) ||
                  (s3.taken && (s3.pc != s1.pc || s3.target != s1.target));
    updateUbtb(target_pc, s3.taken, s3.pc, s3.target);
    if (!s3_ovr) return 0;
    if (s1.taken && s3.taken && s1.target != s3.target) {
        return 3;
    }
    return 2;
}

BPU::BranchPrediction BPU::predictBlock(uint64_t start_pc) {
    BranchPrediction pred{};
    if (in_reset) return pred;
    uint64_t block_end = (start_pc & ~31ULL) + 64;
    for (uint64_t p = start_pc; p < block_end; p += 2) {
        auto sub = predict(p);
        if (sub.taken && sub.target != 0) {
            sub.pc = p;
            return sub;
        }
    }
    return pred;
}

void BPU::update(uint64_t pc, bool taken, uint64_t target, bool mispredict, bool is_call, bool is_ret,
                 bool is_jal, uint64_t ret_addr, uint64_t meta_tosw, uint64_t start_pc) {
    (void)ret_addr;
    (void)meta_tosw;
    if (!in_reset && mispredict) {
        uint64_t eff_start_pc = (start_pc != 0) ? start_pc : (pc & ~31ULL);
        updateUbtb(eff_start_pc, taken || is_jal || is_call || is_ret, pc, target);
    }
    if (in_reset) return;

    size_t align_bank = (pc >> 5) & 1;
    size_t internal_bank = (pc >> 6) & 3;
    size_t bank_idx = align_bank * MainBTBInternalBanks + internal_bank;
    size_t set_idx = (pc >> 8) % MainBTBSets;
    size_t repl_set_idx = (pc >> 6) % MainBTBReplacerSets;
    uint64_t tag = (pc >> 16) & 0xFFFFULL;
    uint8_t pos = static_cast<uint8_t>((pc >> 1) & 0xF);

    auto touch_lru = [&](uint8_t way) {
        auto& lru = mbtb_lru[align_bank][repl_set_idx];
        size_t pos_idx = 0;
        for (size_t i = 0; i < MainBTBWays; ++i) {
            if (lru[i] == way) { pos_idx = i; break; }
        }
        for (size_t i = pos_idx; i > 0; --i) {
            lru[i] = lru[i - 1];
        }
        lru[0] = way;
    };

    bool hit = false;
    size_t hit_way = 0;
    for (size_t w = 0; w < MainBTBWays; ++w) {
        const auto& ent = btb_banks[bank_idx].directRead(set_idx, w);
        if (ent.valid && ent.tag == tag && ent.position == pos) {
            hit = true;
            hit_way = w;
            break;
        }
    }

    if (hit) {
        auto ent = btb_banks[bank_idx].directRead(set_idx, hit_way);
        ent.target = target;
        ent.is_jal = is_jal || is_call || is_ret;
        ent.is_ret = is_ret;
        if (!is_jal && !is_call && !is_ret) {
            if (taken) {
                if (ent.ctr < 1) ent.ctr++;
            } else {
                if (ent.ctr > -2) ent.ctr--;
            }
        }
        btb_banks[bank_idx].directWrite(set_idx, hit_way, ent);
        if (taken || is_jal || is_call || is_ret) {
            touch_lru(static_cast<uint8_t>(hit_way));
        }
    } else if (mispredict && (taken || is_jal || is_call || is_ret)) {
        uint8_t victim_way = mbtb_lru[align_bank][repl_set_idx][MainBTBWays - 1];
        BTBEntry entry;
        entry.valid = true;
        entry.tag = tag;
        entry.position = pos;
        entry.target = target;
        entry.is_jal = is_jal || is_call || is_ret;
        entry.is_ret = is_ret;
        entry.ctr = 0;
        btb_banks[bank_idx].directWrite(set_idx, victim_way, entry);
        touch_lru(victim_way);
    }

    if (!is_jal && !is_call && !is_ret) {
        uint32_t ttag = static_cast<uint32_t>((pc >> 1) ^ (ghr & 0xFFFF));
        for (size_t t = 0; t < TageTableCount; ++t) {
            size_t hist_len = TageHistLengths[t];
            uint64_t folded_ghr = (ghr ^ (ghr >> hist_len)) & 0xFF;
            size_t idx = ((pc >> 1) ^ folded_ghr) % 256;
            auto& ent = tage_tables[t][idx];
            if (ent.tag == ttag) {
                if (taken) {
                    if (ent.ctr < 3) ent.ctr++;
                } else {
                    if (ent.ctr > -4) ent.ctr--;
                }
            } else if (mispredict) {
                ent.tag = ttag;
                ent.ctr = taken ? 1 : -1;
            }
        }
        ghr = (ghr << 1) | (taken ? 1ULL : 0ULL);
    }
}

void BPU::commitRAS(bool is_call, bool is_ret, uint64_t ret_addr, uint64_t meta_tosw) {
    if (in_reset) return;
    if (is_call) {
        ras_commit_stack[ras_commit_sp % RasCommitStackSize] = ret_addr;
        ras_commit_sp++;
        if (meta_tosw > ras_bos) ras_bos = meta_tosw;
    } else if (is_ret) {
        if (ras_commit_sp > 0) ras_commit_sp--;
    }
}

void BPU::pushRAS(uint64_t return_addr) {
    size_t w = ras_tosw % RasSpecQueueSize;
    ras_spec_queue[w] = return_addr;
    ras_spec_nos[w] = ras_tosr;
    ras_tosr = ras_tosw;
    ras_tosw++;
}

uint64_t BPU::peekRAS() const noexcept {
    if (ras_tosr >= ras_bos && ras_tosr < ras_tosw && (ras_tosw - ras_tosr) <= RasSpecQueueSize) {
        return ras_spec_queue[ras_tosr % RasSpecQueueSize];
    }
    if (ras_commit_sp > 0) {
        return ras_commit_stack[(ras_commit_sp - 1) % RasCommitStackSize];
    }
    return 0;
}

uint64_t BPU::popRAS() {
    if (ras_tosr >= ras_bos && ras_tosr < ras_tosw && (ras_tosw - ras_tosr) <= RasSpecQueueSize) {
        uint64_t top = ras_spec_queue[ras_tosr % RasSpecQueueSize];
        ras_tosr = ras_spec_nos[ras_tosr % RasSpecQueueSize];
        return top;
    }
    if (ras_commit_sp > 0) {
        return ras_commit_stack[(ras_commit_sp - 1) % RasCommitStackSize];
    }
    return 0;
}

} // namespace gem5::kmhv3
