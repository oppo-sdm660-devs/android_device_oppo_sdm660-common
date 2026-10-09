/* SPDX-License-Identifier: BSD-3-Clause */
#define LOG_TAG "VSTAB_MMS"

#include "QCamera3MmsChannel.h"
#include "QCamera3HWI.h"
#include "QCamera3EisSnapshot.h"
#include "QCamera3MmsGl.h"

extern "C" {
#include "mm_camera_dbg.h"
}

#include <cutils/properties.h>
#include <errno.h>
#include <log/log.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <ui/GraphicBufferMapper.h>
#include <ui/Rect.h>

#ifndef EUCLEAN
/* Diagnostic errno: the session latched into pass-through. */
#define EUCLEAN 117
#endif

namespace qcamera {
namespace {
int64_t bootTime() {
    struct timespec now;
    if (clock_gettime(CLOCK_BOOTTIME, &now)) return 0;
    return int64_t(now.tv_sec) * 1000000000LL + now.tv_nsec;
}
QCamera3MmsVstab::RetentionPlan retentionForProfile(const QCamera3MmsProfile &profile) {
    const QCamera3MmsVstab::Configuration config = {profile.path, profile.inputWidth,
        profile.inputHeight, profile.outputWidth, profile.outputHeight, 1, 250000000};
    QCamera3MmsVstab::RetentionPlan plan;
    (void)QCamera3MmsVstab::retentionPlan(config, plan);
    return plan;
}
}
QCamera3MmsChannel::QCamera3MmsChannel(uint32_t cameraHandle, uint32_t channelHandle,
        mm_camera_ops_t *ops, channel_cb_routine callback, channel_cb_buffer_err bufferError,
        cam_padding_info_t *padding, void *user, camera3_stream_t *stream,
        cam_feature_mask_t features, QCamera3Channel *metadataChannel,
        const QCamera3MmsProfile &profile)
    : QCamera3MmsChannel(cameraHandle, channelHandle, ops, callback, bufferError,
            padding, user, stream, features, metadataChannel, profile,
            retentionForProfile(profile)) {}
QCamera3MmsChannel::QCamera3MmsChannel(uint32_t cameraHandle, uint32_t channelHandle,
        mm_camera_ops_t *ops, channel_cb_routine callback, channel_cb_buffer_err bufferError,
        cam_padding_info_t *padding, void *user, camera3_stream_t *stream,
        cam_feature_mask_t features, QCamera3Channel *metadataChannel,
        const QCamera3MmsProfile &profile, const QCamera3MmsVstab::RetentionPlan &retention)
    : QCamera3RegularChannel(cameraHandle, channelHandle, ops, callback, bufferError,
            padding, user, stream, CAM_STREAM_TYPE_VIDEO, features, metadataChannel,
            retention.bufferCount), mProfile(profile), mRetention(retention),
      mBufferCount(retention.bufferCount), mInputMemory(retention.bufferCount, false),
      mOutputMemory(0, false) {
    setUBWCEnabled(false);
}
QCamera3MmsChannel::~QCamera3MmsChannel() {
    stop();
    // Stream stop/deinit runs before the heap memory is released.
    destroy();
    mInputMemory.clear();
    pthread_cond_destroy(&mCondition);
    pthread_mutex_destroy(&mLock);
}
int32_t QCamera3MmsChannel::initialize(cam_is_type_t) {
    if (m_numStreams) return 0;
    if (!mBufferCount || !mCamera3Stream || mCamera3Stream->rotation != CAMERA3_STREAM_ROTATION_0 ||
            mCamera3Stream->width != mProfile.outputWidth ||
            mCamera3Stream->height != mProfile.outputHeight) return -EINVAL;
    mIsType = IS_TYPE_NONE;
    mStreamType = CAM_STREAM_TYPE_VIDEO;
    mStreamFormat = CAM_FORMAT_YUV_420_NV12;
    cam_dimension_t dimensions = {int32_t(mProfile.inputWidth), int32_t(mProfile.inputHeight)};
    return QCamera3Channel::addStream(mStreamType, mStreamFormat, dimensions,
            ROTATE_0, mBufferCount, mPostProcMask, IS_TYPE_NONE);
}
int32_t QCamera3MmsChannel::start() {
    if (m_bIsActive) return 0;
    // Bring the optional GPU backend up ahead of the first frame; non-fatal.
    QCamera3MmsGl::refreshGate();
    // Refresh opt-in stabilizer diagnostics for each session.
    char debugValue[PROPERTY_VALUE_MAX] = {};
    property_get("persist.vendor.camera.oppo.vstab.debug", debugValue, "0");
    pthread_mutex_lock(&mLock);
    mVstabDiagnosticsValid = false;
    mVstabResultCount = mVstabResultNext = 0;
    mEisCandidateCount = mEisCandidateNext = 0;
    mEisSelectionValid = false;
    mDebugLog.store(atoi(debugValue) != 0);
    mLogCounter = 0;
    pthread_mutex_unlock(&mLock);
    if (QCamera3MmsGl::enabled() || QCamera3MmsGl::probeRequested())
        QCamera3MmsGl::prewarm();
    int32_t status = mMms.gyroPeriodNs() ? 0 : prepare();
    if (status) {
        // Stock MMS engine unusable: run the native gyro stabiliser for this session.
        (void)prepareNative();
    }
    pthread_mutex_lock(&mLock);
    mStopping = false;
    mEffectCancelled.store(false);
    pthread_mutex_unlock(&mLock);
    status = pthread_create(&mWorker, nullptr, workerEntry, this);
    if (status) { mGyro.stop(); mMms.flush(); return -status; }
    mWorkerStarted = true;
    status = QCamera3Channel::start();
    if (status) stop();
    return status;
}
int32_t QCamera3MmsChannel::probeProfile(const QCamera3MmsProfile &profile) {
    const QCamera3MmsVstab::Configuration config = {profile.path, profile.inputWidth,
        profile.inputHeight, profile.outputWidth, profile.outputHeight, 1, 250000000};
    return QCamera3MmsVstab::probe(config);
}
int32_t QCamera3MmsChannel::prepare() {
    if (!mBufferCount) return -EINVAL;
    mGyro.stop();
    mGyroVstab.reset();
    mGyroVstab.setEnabled(true);
    mNativeVstab = false;
    mLastVstabStatus = 0;
    QCamera3MmsVstab::Configuration config = {mProfile.path, mProfile.inputWidth,
        mProfile.inputHeight, mProfile.outputWidth, mProfile.outputHeight, 1, 250000000};
    int32_t status = mMms.configure(config);
    if (status) return status;
    status = mGyro.start(mMms, wake, this);
    if (!status) {
        status = mGyro.addListener(this);
        if (status == -EALREADY) status = 0;
    }
    if (status) { mGyro.stop(); mMms.flush(); return status; }
    ALOGI("MMS retention video=%ux%u source=%ux%u buffers=%u futureNs=%lld coreWaitNs=%lld "
            "captureWaitNs=%lld plannedBytes=%zu", mProfile.outputWidth, mProfile.outputHeight,
            mProfile.inputWidth, mProfile.inputHeight, mBufferCount,
            static_cast<long long>(mRetention.futureNs), static_cast<long long>(mRetention.coreWaitNs),
            static_cast<long long>(mRetention.captureWaitNs), mRetention.memoryBytes);
    return status;
}
int32_t QCamera3MmsChannel::prepareNative() {
    mGyro.stop();
    mMms.flush();
    mGyroVstab.reset();
    mGyroVstab.setEnabled(true);
    mNativeVstab = true;
    mLastVstabStatus = mGyro.start(*this, 5000000);
    return mLastVstabStatus;
}
int32_t QCamera3MmsChannel::onGyro(int64_t timestampNs, const float velocity[3]) {
    const int32_t status = mGyroVstab.addGyro(timestampNs, velocity);
    if (!status) wake(this);
    return status;
}
bool QCamera3MmsChannel::stabilizationReady() const {
    if (!mGyro.started()) return false;
    if (!mNativeVstab) return mMms.gyroPeriodNs() > 0 && !mMms.coreDegraded();
    pthread_mutex_lock(&mLock);
    const float focal = mFocalLengthPx;
    pthread_mutex_unlock(&mLock);
    return focal >= QCamera3GyroVstab::kMinFocalPx &&
            focal <= QCamera3GyroVstab::kMaxFocalPx && mGyroVstab.gyroSamples() > 0;
}
int32_t QCamera3MmsChannel::stop() {
    mEffectCancelled.store(true);
    pthread_mutex_lock(&mLock);
    mStopping = true;
    pthread_cond_broadcast(&mCondition);
    pthread_mutex_unlock(&mLock);
    mMms.flush(); // Cancels before waiting for an active core call.
    mGyro.stop();
    if (mWorkerStarted) {
        pthread_join(mWorker, nullptr);
        mWorkerStarted = false;
    }
    int32_t status = m_bIsActive ? QCamera3Channel::stop() : 0;
    pthread_mutex_lock(&mLock);
    for (Pending &pending : mPending) pending = {};
    memset(mInputBusy, 0, sizeof(mInputBusy));
    mEnabled = false;
    mVstabDiagnosticsValid = false;
    mVstabResultCount = mVstabResultNext = 0;
    mEisCandidateCount = mEisCandidateNext = 0;
    mEisSelectionValid = false;
    pthread_mutex_unlock(&mLock);
    mGyroVstab.reset();
    mOutputMemory.unregisterBuffers();
    // HWI flush returns outstanding buffers with error; do not return them twice.
    return status;
}
int32_t QCamera3MmsChannel::flush() {
    // Called after pending buffers drain; keep the stream, drop pre-flush gyro history.
    mMms.flush();
    mGyro.stop();
    pthread_mutex_lock(&mLock);
    mVstabDiagnosticsValid = false;
    mVstabResultCount = mVstabResultNext = 0;
    mEisCandidateCount = mEisCandidateNext = 0;
    mEisSelectionValid = false;
    pthread_mutex_unlock(&mLock);
    int32_t status = prepare();
    if (status) status = prepareNative();
    return status;
}
void QCamera3MmsChannel::setStabilizationEnabled(bool enabled, float zoom) {
    pthread_mutex_lock(&mLock);
    mEnabled = enabled;
    mZoom = zoom;
    if (!enabled) {
        mEisCandidateCount = mEisCandidateNext = 0;
        mEisSelectionValid = false;
    }
    pthread_mutex_unlock(&mLock);
}
void QCamera3MmsChannel::setStabilizationCalibration(float focalLengthPx) {
    pthread_mutex_lock(&mLock); mFocalLengthPx = focalLengthPx; pthread_mutex_unlock(&mLock);
}
int32_t QCamera3MmsChannel::request(buffer_handle_t *buffer, uint32_t number, int &indexUsed) {
    if (!buffer || !*buffer) return -EINVAL;
    int32_t status = 0;
    int outputIndex = mOutputMemory.getMatchBufIndex(buffer);
    if (outputIndex < 0) {
        if (!m_numStreams && (status = initialize(IS_TYPE_NONE))) return status;
        status = mOutputMemory.registerBuffer(buffer, CAM_STREAM_TYPE_VIDEO);
        if (status) return status;
        outputIndex = mOutputMemory.getMatchBufIndex(buffer);
    }
    if (!m_bIsActive && (status = start())) return status;
    // Input and framework registries are separate; neither reserves the other's slots.
    if (outputIndex < 0) return -EINVAL;
    if (unsigned(outputIndex) >= mBufferCount) {
        mOutputMemory.unregisterBuffer(outputIndex); return -EBUSY;
    }
    const int index = outputIndex;
    pthread_mutex_lock(&mLock);
    if (mStopping || mInputBusy[index]) {
        pthread_mutex_unlock(&mLock); return -EBUSY;
    }
    Pending &pending = mPending[index];
    pending = {};
    pending.buffer = buffer; pending.frameNumber = number; pending.order = ++mOrder;
    pending.outputIndex = outputIndex;
    pending.queuedNs = bootTime(); pending.active = true; pending.enabled = mEnabled;
    pending.frame.zoom = mZoom;
    pending.focalLengthPx = mFocalLengthPx;
    mInputBusy[index] = true;
    pthread_mutex_unlock(&mLock);
    mOutputMemory.markFrameNumber(outputIndex, number);
    mInputMemory.markFrameNumber(index, number);
    status = mStreams[0]->bufDone(index);
    if (status) {
        pthread_mutex_lock(&mLock); pending = {}; mInputBusy[index] = false;
        pthread_mutex_unlock(&mLock);
        mOutputMemory.markFrameNumber(outputIndex, -1); mInputMemory.markFrameNumber(index, -1);
        mOutputMemory.unregisterBuffer(outputIndex);
        return status;
    }
    indexUsed = index;
    wake(this);
    return 0;
}
QCamera3StreamMem *QCamera3MmsChannel::getStreamBufs(uint32_t length) {
    const size_t pixels = size_t(mProfile.outputWidth) * mProfile.outputHeight;
    const size_t reserved = pixels * 3 / 2 * (mBufferCount + 4);
    if (reserved + size_t(length) * (mBufferCount + 2) >
            QCamera3MmsVstab::kVideoMemoryLimit) return nullptr;
    if (!mInputMemory.getCnt() && mInputMemory.allocateAll(length)) return nullptr;
    return &mInputMemory;
}
void QCamera3MmsChannel::putStreamBufs() {
    mInputMemory.clear();
    mOutputMemory.unregisterBuffers();
}
void QCamera3MmsChannel::streamCbRoutine(mm_camera_super_buf_t *frame, QCamera3Stream *stream) {
    if (!frame) return;
    if (!stream || frame->num_bufs != 1 || !frame->bufs[0] || frame->bufs[0]->buf_idx >= mBufferCount) {
        free(frame); return;
    }
    mm_camera_buf_def_t *buffer = frame->bufs[0];
    unsigned index = buffer->buf_idx;
    cam_frame_len_offset_t layout = {};
    stream->getFrameOffset(layout);
    int32_t cacheStatus = mInputMemory.invalidateCache(index);
    pthread_mutex_lock(&mLock);
    Pending &pending = mPending[index];
    if (!mStopping && pending.active && !pending.imageReady) {
        pending.cameraHandle = frame->camera_handle;
        pending.sensorFrameNumber = buffer->frame_idx;
        if (pending.cameraHandle != m_camHandle) pending.failure = -EPROTO;
        // Signed 32-bit tv_sec: convert before multiplying.
        if (buffer->ts.tv_sec < 0 || buffer->ts.tv_nsec < 0 || buffer->ts.tv_nsec >= 1000000000)
            pending.failure = -EPROTO;
        else pending.imageTimestampNs = int64_t(buffer->ts.tv_sec) * 1000000000LL + buffer->ts.tv_nsec;
        pending.processedNs = pending.imageTimestampNs;
        if (IS_BUFFER_ERROR(buffer->flags)) pending.failure = -EIO;
        else if (cacheStatus) pending.failure = cacheStatus;
        else if (layout.num_planes != 2 || !buffer->buffer ||
                buffer->frame_len < layout.frame_len || layout.mp[0].stride <= 0 ||
                layout.mp[1].stride <= 0 || layout.mp[0].scanline <= 0 || layout.mp[1].scanline <= 0) {
            pending.failure = -EINVAL;
        } else {
            pending.image = {static_cast<uint8_t *>(buffer->buffer), buffer->frame_len,
                mProfile.inputWidth, mProfile.inputHeight, layout.mp[0].offset,
                size_t(layout.mp[0].len) + layout.mp[1].offset,
                uint32_t(layout.mp[0].stride), uint32_t(layout.mp[1].stride),
                uint32_t(layout.mp[0].scanline), uint32_t(layout.mp[1].scanline)};
        }
        pending.imageReady = true;
    } else if (!pending.active && mInputBusy[index]) {
        mInputBusy[index] = false;
        mOutputMemory.unregisterBuffer(index);
    }
    pthread_cond_broadcast(&mCondition);
    pthread_mutex_unlock(&mLock);
    free(frame);
}
void QCamera3MmsChannel::queueMmsSensorMetadata(uint32_t number, uint32_t cameraHandle,
        uint32_t sensorFrameNumber, const metadata_buffer_t *metadata) {
    if (cameraHandle != m_camHandle || !metadata) return;
    const int64_t *timestamp = nullptr, *exposure = nullptr;
    if (metadata->is_valid[CAM_INTF_META_SENSOR_TIMESTAMP])
        timestamp = POINTER_OF_META(CAM_INTF_META_SENSOR_TIMESTAMP, metadata);
    if (metadata->is_valid[CAM_INTF_META_SENSOR_EXPOSURE_TIME])
        exposure = POINTER_OF_META(CAM_INTF_META_SENSOR_EXPOSURE_TIME, metadata);
    pthread_mutex_lock(&mLock);
    for (Pending &pending : mPending) {
        if (!pending.active || pending.frameNumber != number || pending.metadataReady) continue;
        pending.metadataSensorFrameNumber = sensorFrameNumber;
        pending.exposureStartTimestampNs = timestamp ? *timestamp : 0;
        pending.frame = {number, 0, exposure ? *exposure : 0,
                pending.frame.zoom};
        pending.metadataReady = true;
        break;
    }
    pthread_cond_broadcast(&mCondition);
    pthread_mutex_unlock(&mLock);
}
int32_t QCamera3MmsChannel::timeoutFrame(uint32_t number) {
    pthread_mutex_lock(&mLock);
    for (Pending &pending : mPending)
        if (pending.active && pending.frameNumber == number) pending.failure = -ETIMEDOUT;
    pthread_cond_broadcast(&mCondition);
    pthread_mutex_unlock(&mLock);
    return 0;
}
// Records one warped frame as an EIS still-selection candidate.
void QCamera3MmsChannel::recordEisCandidate(const QCamera3MmsVstab::Result &result,
        const Pending &pending) {
    QCamera3EisSnapshot::Candidate candidate;
    if (!QCamera3EisSnapshot::fromMmsResult(result, 1, 1, -1, 0, candidate)) return;
    pthread_mutex_lock(&mLock);
    mEisCandidates[mEisCandidateNext] = candidate;
    mEisCandidateNext = (mEisCandidateNext + 1) % QCamera3EisSnapshot::MAX_CANDIDATES;
    if (mEisCandidateCount < QCamera3EisSnapshot::MAX_CANDIDATES) ++mEisCandidateCount;
    pthread_mutex_unlock(&mLock);
    native_eis_state_t eis = {};
    getEisState(eis);
    QCamera3EisSnapshot::EisState state;
    state.enabled = eis.enabled;
    state.configured = eis.configured;
    state.coreStatus = eis.coreStatus;
    state.gyroValid = eis.gyroValid;
    state.gyroPeriodNs = eis.gyroPeriodNs;
    state.version = eis.version;
    QCamera3EisSnapshot::Options options;
    options.requireStabilized = 1;
    options.nowNs = pending.processedNs > 0 ? pending.processedNs : bootTime();
    options.maxAgeNs = 250000000;
    options.frameNumber = pending.frameNumber;
    QCamera3EisSnapshot::Candidate ring[QCamera3EisSnapshot::MAX_CANDIDATES] = {};
    uint32_t count = 0;
    pthread_mutex_lock(&mLock);
    count = mEisCandidateCount;
    for (uint32_t i = 0; i < count; ++i)
        ring[i] = mEisCandidates[(mEisCandidateNext + QCamera3EisSnapshot::MAX_CANDIDATES -
                count + i) % QCamera3EisSnapshot::MAX_CANDIDATES];
    pthread_mutex_unlock(&mLock);
    if (!QCamera3EisSnapshot::validOptions(options) || count == 0) return;
    QCamera3EisSnapshot::Result selectResult;
    QCamera3EisSnapshot::Selection selection;
    if (mEisSnapshot.select(state, ring, count, options, selectResult, selection,
            &mEffectCancelled) == NO_ERROR) {
        pthread_mutex_lock(&mLock);
        mEisSelection = selection;
        mEisSelectionValid = true;
        pthread_mutex_unlock(&mLock);
    }
}

bool QCamera3MmsChannel::getEisSelection(QCamera3EisSnapshot::Selection &selection) const {
    pthread_mutex_lock(&mLock);
    const bool valid = mEisSelectionValid;
    if (valid) selection = mEisSelection;
    pthread_mutex_unlock(&mLock);
    return valid;
}

// Native gyro stabilisation for a session the stock MMS engine cannot serve.
int32_t QCamera3MmsChannel::runNativeVstab(Pending &pending,
        const QCamera3MmsVstab::Image &work, int64_t nowNs) {
    (void)nowNs;
    const int32_t copied = QCamera3MmsVstab::renderPassthrough(pending.image, work,
            &mEffectCancelled);
    if (copied) return copied;
    QCamera3GyroVstab::Options options;
    options.strength = 100;
    options.maxCropPercent = 8;
    options.windowNs = 33333333;
    options.timestampNs = pending.frame.timestampNs > 0 ? pending.frame.timestampNs :
            pending.processedNs;
    options.frameNumber = pending.frameNumber;
    options.focalLengthPx = pending.focalLengthPx;
    options.path = QCamera3GyroVstab::PATH_NATIVE;
    options.passthrough = 1;
    QCamera3GyroVstab::Result result;
    const int32_t status = mGyroVstab.process(work, work, options, result, &mEffectCancelled);
    // Native path is CPU-only: renderer 0, gpuStatus 0.
    recordVstabDiagnostics(result.path, result.reason, result.gyroCount, result.coreStatus,
            0, 0, pending.frameNumber);
    return status;
}

bool QCamera3MmsChannel::getVstabDiagnostics(VstabDiagnostics &diagnostics) const {
    pthread_mutex_lock(&mLock);
    const bool valid = mVstabDiagnosticsValid;
    if (valid) diagnostics = mVstabDiagnostics;
    pthread_mutex_unlock(&mLock);
    return valid;
}

bool QCamera3MmsChannel::getVstabDiagnostics(uint32_t frameNumber,
        VstabDiagnostics &diagnostics) const {
    pthread_mutex_lock(&mLock);
    bool valid = false;
    for (uint32_t i = 0; i < mVstabResultCount; ++i) {
        const uint32_t index = (mVstabResultNext + kBuffers * 2 - 1 - i) % (kBuffers * 2);
        if (mVstabResults[index].frameNumber != frameNumber) continue;
        diagnostics = mVstabResults[index];
        valid = true;
        break;
    }
    pthread_mutex_unlock(&mLock);
    return valid;
}

void QCamera3MmsChannel::recordVstabDiagnostics(int32_t path, int32_t reason,
        int32_t gyroCount, int32_t coreStatus, int32_t renderer, int32_t gpuStatus,
        uint32_t frameNumber) {
    // One lock: path and execution unit always describe the same frame.
    pthread_mutex_lock(&mLock);
    mVstabDiagnostics.frameNumber = frameNumber;
    mVstabDiagnostics.path = path;
    mVstabDiagnostics.reason = reason;
    mVstabDiagnostics.gyroCount = gyroCount;
    mVstabDiagnostics.coreStatus = coreStatus;
    mVstabDiagnostics.renderer = renderer;
    mVstabDiagnostics.gpuStatus = gpuStatus;
    mVstabDiagnosticsValid = true;
    mVstabResults[mVstabResultNext] = mVstabDiagnostics;
    mVstabResultNext = (mVstabResultNext + 1) % (kBuffers * 2);
    if (mVstabResultCount < kBuffers * 2) ++mVstabResultCount;
    pthread_mutex_unlock(&mLock);
}

bool QCamera3MmsChannel::getEisState(native_eis_state_t &state) {
    state = {};
    pthread_mutex_lock(&mLock);
    const bool enabled = mEnabled;
    pthread_mutex_unlock(&mLock);
    const int64_t periodNs = mNativeVstab ? mGyro.periodNs() : mMms.gyroPeriodNs();
    const bool gyro = mGyro.started();
    state.valid = 1;
    state.enabled = enabled ? 1 : 0;
    state.configured = periodNs > 0 ? 1 : 0;
    // -EUCLEAN marks a session that latched into pass-through.
    state.coreStatus = mNativeVstab ? mLastVstabStatus :
            (periodNs > 0 ? (mMms.coreDegraded() ? -EUCLEAN :
                    mMms.lastCoreStatus()) : -ENODEV);
    state.gyroValid = gyro ? 1 : 0;
    state.gyroPeriodNs = periodNs;
    state.version = (periodNs > 0 && gyro) ? QCamera3EisSnapshot::kEis2 :
            QCamera3EisSnapshot::kEisNone;
    return true;
}

void QCamera3MmsChannel::wake(void *user) {
    auto *channel = static_cast<QCamera3MmsChannel *>(user);
    pthread_cond_signal(&channel->mCondition);
}
void *QCamera3MmsChannel::workerEntry(void *user) {
    static_cast<QCamera3MmsChannel *>(user)->run(); return nullptr;
}
int32_t QCamera3MmsChannel::output(Pending &pending, int64_t nowNs) {
    const size_t pixels = size_t(mProfile.outputWidth) * mProfile.outputHeight;
    uint8_t *data = static_cast<uint8_t *>(malloc(pixels * 3 / 2));
    if (!data) return -ENOMEM;
    QCamera3MmsVstab::Image destination = {data, pixels * 3 / 2,
        mProfile.outputWidth, mProfile.outputHeight, 0, pixels,
        mProfile.outputWidth, mProfile.outputWidth, mProfile.outputHeight, mProfile.outputHeight / 2};
    // Latched session: skip the core and its full-frame enqueue copy.
    if (!mNativeVstab && pending.enabled && mMms.coreDegraded()) {
        free(data);
        return outputPassthrough(pending, -EUCLEAN);
    }
    if (pending.enabled) {
        if (pending.frame.exposureNs <= 0 || pending.exposureStartTimestampNs <= 0 ||
                !mGyro.started()) {
            free(data);
            return outputPassthrough(pending, -ENODATA);
        }
        // Stock MMS takes the image SOF; metadata 149 is exposure start, which
        // also subtracts exposure and sensor readout timing from that SOF.
        if (pending.sensorFrameNumber != pending.metadataSensorFrameNumber ||
                pending.imageTimestampNs < pending.exposureStartTimestampNs ||
                pending.frame.exposureNs >
                        pending.imageTimestampNs - pending.exposureStartTimestampNs) {
            free(data);
            return outputPassthrough(pending, -EPROTO);
        }
    }
    pending.frame.timestampNs = pending.imageTimestampNs;
    int32_t status;
    bool logWanted = false, logDegraded = false, logGyroValid = false;
    int32_t logPath = QCamera3GyroVstab::PATH_STOCK;
    int32_t logCoreStatus = 0, logFallback = 0, logRenderer = 0, logGpuStatus = 0;
    int32_t logAddGyroFailures = 0;
    int64_t logGyroDelta = 0;
    if (pending.enabled && mNativeVstab) {
        const int32_t vstabStatus = runNativeVstab(pending, destination, nowNs);
        mLastVstabStatus = vstabStatus;
        // Documented refusals leave the pass-through frame delivered.
        status = (vstabStatus == -ENODATA || vstabStatus == -ETIMEDOUT ||
                vstabStatus == -ERANGE || vstabStatus == -ENOSYS) ? 0 : vstabStatus;
        logWanted = true;
        logPath = QCamera3GyroVstab::PATH_NATIVE;
        logFallback = vstabStatus;
    } else if (pending.enabled) {
        if (!pending.enqueued) {
            status = mMms.enqueue(pending.image, pending.frame, nowNs);
            if (status) {
                free(data);
                return status == -ECANCELED ? status : outputPassthrough(pending, status);
            }
            pending.enqueued = true;
        }
        QCamera3MmsVstab::Result result = {};
        status = mMms.processNext(destination, nowNs, result);
        pending.coreTimeNs = result.coreTimeNs;
        pending.renderTimeNs = result.renderTimeNs;
        if (!status && result.frame.frameNumber != pending.frameNumber) status = -EPROTO;
        // Only frames the core really warped are EIS selection candidates.
        if (!status && result.fallbackReason == 0) recordEisCandidate(result, pending);
        if (result.frame.frameNumber == pending.frameNumber && status != -EAGAIN) {
            const int32_t reason = status == 0
                    ? (result.fallbackReason != 0 ? result.fallbackReason :
                            QCamera3GyroVstab::REASON_OK)
                    : status;
            // Execution unit of this same frame; 0 if no rasteriser ran.
            const QCamera3MmsGl::Status gl = QCamera3MmsGl::lastStatus();
            QCamera3MmsGyroSource::Stats stats;
            int32_t gyroCount = -1;
            if (mGyro.getStats(stats))
                gyroCount = stats.gyroEvents > uint64_t(INT32_MAX) ? INT32_MAX :
                        static_cast<int32_t>(stats.gyroEvents);
            recordVstabDiagnostics(QCamera3GyroVstab::PATH_STOCK, reason, gyroCount,
                    result.coreStatus, status == 0 ? gl.renderer : 0,
                    status == 0 ? gl.gpuStatus : 0, pending.frameNumber);
            if (status != -ECANCELED) {
                logWanted = true;
                logPath = QCamera3GyroVstab::PATH_STOCK;
                logCoreStatus = result.coreStatus;
                logFallback = result.fallbackReason != 0 ? result.fallbackReason :
                        (status < 0 ? status : 0);
                logDegraded = result.coreDegraded;
                logRenderer = status == 0 ? gl.renderer : 0;
                logGpuStatus = status == 0 ? gl.gpuStatus : 0;
                logGyroDelta = result.gyroDeltaNs;
                logGyroValid = result.gyroDeltaNs != INT64_MIN;
                logAddGyroFailures = result.addGyroFailures;
            }
        }
    } else {
        // EIS OFF: un-stabilised pass-through.
        const int64_t started = bootTime();
        status = QCamera3MmsVstab::renderPassthrough(pending.image, destination);
        pending.renderTimeNs = bootTime() - started;
        int32_t renderer = 0, gpuStatus = 0;
        if (QCamera3MmsGl::enabled()) {
            const QCamera3MmsGl::Status gl = QCamera3MmsGl::lastStatus();
            renderer = gl.renderer;
            gpuStatus = gl.gpuStatus;
            logRenderer = gl.renderer;
            logGpuStatus = gl.gpuStatus;
        }
        recordVstabDiagnostics(QCamera3GyroVstab::PATH_NONE,
                QCamera3GyroVstab::REASON_DISABLED, 0, 0, renderer, gpuStatus,
                pending.frameNumber);
        logWanted = true;
        logPath = QCamera3GyroVstab::PATH_NONE;
        logFallback = status < 0 ? status : QCamera3GyroVstab::REASON_DISABLED;
        logDegraded = mMms.coreDegraded();
    }
    if (!status && !mEffectCancelled.load()) {
        const int64_t started = bootTime();
        status = writeBack(pending, data);
        pending.writeBackTimeNs = bootTime() - started;
    }
    if (!status && mEffectCancelled.load()) status = -ECANCELED;
    if (logWanted)
        logVstabFrame(pending, logPath, logCoreStatus, logFallback, logDegraded,
                logRenderer, logGpuStatus, logGyroDelta, logGyroValid,
                logAddGyroFailures);
    const int32_t completed = status;
    free(data);
    return completed;
}
int32_t QCamera3MmsChannel::writeBack(Pending &pending, uint8_t *data) {
    auto &mapper = android::GraphicBufferMapper::get();
    android_ycbcr layout = {};
    int32_t status = mapper.lockYCbCr(*pending.buffer, GRALLOC_USAGE_SW_WRITE_OFTEN,
            android::Rect(mProfile.outputWidth, mProfile.outputHeight), &layout);
    if (status) return status;
    if (!layout.y || !layout.cb || !layout.cr || !layout.chroma_step ||
            layout.chroma_step > 2 || layout.ystride < mProfile.outputWidth ||
            layout.cstride < (mProfile.outputWidth / 2 - 1) * layout.chroma_step + 1) {
        status = -EINVAL;
    } else {
        const size_t pixels = size_t(mProfile.outputWidth) * mProfile.outputHeight;
        for (uint32_t row = 0; row < mProfile.outputHeight; ++row)
            memcpy(static_cast<uint8_t *>(layout.y) + row * layout.ystride,
                    data + row * mProfile.outputWidth, mProfile.outputWidth);
        // Common interleaved NV12/NV21 chroma: one memcpy per row.
        const bool interleaved = layout.chroma_step == 2 &&
                static_cast<uint8_t *>(layout.cr) == static_cast<uint8_t *>(layout.cb) + 1 &&
                layout.cstride == size_t(mProfile.outputWidth);
        const bool nv21 = layout.chroma_step == 2 &&
                static_cast<uint8_t *>(layout.cb) == static_cast<uint8_t *>(layout.cr) + 1;
        if (interleaved) {
            for (uint32_t row = 0; row < mProfile.outputHeight / 2; ++row)
                memcpy(static_cast<uint8_t *>(layout.cb) + row * layout.cstride,
                        data + pixels + row * mProfile.outputWidth, mProfile.outputWidth);
        } else if (nv21) {
            for (uint32_t row = 0; row < mProfile.outputHeight / 2; ++row) {
                uint8_t *vu = static_cast<uint8_t *>(layout.cr) + row * layout.cstride;
                const uint8_t *uv = data + pixels + row * mProfile.outputWidth;
                for (uint32_t col = 0; col < mProfile.outputWidth; col += 2) {
                    vu[col] = uv[col + 1]; vu[col + 1] = uv[col];
                }
            }
        } else {
            for (uint32_t row = 0; row < mProfile.outputHeight / 2; ++row)
                for (uint32_t col = 0; col < mProfile.outputWidth / 2; ++col) {
                    static_cast<uint8_t *>(layout.cb)[row * layout.cstride + col * layout.chroma_step] =
                            data[pixels + row * mProfile.outputWidth + col * 2];
                    static_cast<uint8_t *>(layout.cr)[row * layout.cstride + col * layout.chroma_step] =
                            data[pixels + row * mProfile.outputWidth + col * 2 + 1];
                }
        }
    }
    const int32_t unlock = mapper.unlock(*pending.buffer);
    return status ? status : unlock;
}
int32_t QCamera3MmsChannel::outputPassthrough(Pending &pending, int32_t reason) {
    const size_t pixels = size_t(mProfile.outputWidth) * mProfile.outputHeight;
    uint8_t *data = static_cast<uint8_t *>(malloc(pixels * 3 / 2));
    if (!data) return -ENOMEM;
    QCamera3MmsVstab::Image destination = {data, pixels * 3 / 2,
        mProfile.outputWidth, mProfile.outputHeight, 0, pixels,
        mProfile.outputWidth, mProfile.outputWidth, mProfile.outputHeight, mProfile.outputHeight / 2};
    const int64_t started = bootTime();
    int32_t status = QCamera3MmsVstab::renderPassthrough(pending.image, destination);
    pending.renderTimeNs = bootTime() - started;
    if (!status) {
        // Release the retained copy so its mesh cannot apply to the next buffer.
        if (pending.enqueued) (void)mMms.discard(pending.frameNumber);
        const QCamera3MmsGl::Status gl = QCamera3MmsGl::lastStatus();
        const bool gpuSelectable = QCamera3MmsGl::enabled();
        const int32_t renderer = gpuSelectable ? gl.renderer : 0;
        const int32_t gpuStatus = gpuSelectable ? gl.gpuStatus : 0;
        QCamera3MmsGyroSource::Stats stats;
        int32_t gyroCount = -1;
        if (mGyro.getStats(stats))
            gyroCount = stats.gyroEvents > uint64_t(INT32_MAX) ? INT32_MAX :
                    static_cast<int32_t>(stats.gyroEvents);
        recordVstabDiagnostics(QCamera3GyroVstab::PATH_STOCK, reason, gyroCount,
                mMms.lastCoreStatus(), renderer, gpuStatus, pending.frameNumber);
        const int64_t writeStarted = bootTime();
        status = writeBack(pending, data);
        pending.writeBackTimeNs = bootTime() - writeStarted;
        if (!mEffectCancelled.load())
            logVstabFrame(pending, QCamera3GyroVstab::PATH_STOCK, mMms.lastCoreStatus(),
                    reason, mMms.coreDegraded(), renderer, gpuStatus, INT64_MIN, false,
                    mMms.addGyroFailures());
    }
    free(data);
    return status;
}
void QCamera3MmsChannel::logVstabFrame(const Pending &pending, int32_t path,
        int32_t coreStatus, int32_t fallbackReason, bool degraded, int32_t renderer,
        int32_t gpuStatus, int64_t gyroDeltaNs, bool gyroDeltaValid,
        int32_t addGyroFailures) {
    if (!mDebugLog.load()) return;
    const uint64_t sequence = ++mLogCounter;
    // First 20 frames of the session, then one line every 60 frames.
    if (sequence > 20 && (sequence % 60) != 0) return;
    QCamera3MmsGyroSource::Stats stats;
    const bool haveStats = mGyro.getStats(stats);
    ALOGW("vstab frame=%u camera=%u sensorFrame=%u metadataSensorFrame=%u imageSofNs=%lld "
            "exposureStartNs=%lld exposureNs=%lld seq=%llu path=%d coreStatus=%d fallback=%d degraded=%d "
            "renderer=%d gpuStatus=%d gyroEvents=%llu gyroEngineOk=%llu "
            "gyroEngineErr=%llu gyroLastErr=%d feedLastErr=%d gyroDeltaValid=%d "
            "gyroDeltaNs=%lld addGyroErr=%d stats=%d queuedAgeNs=%lld coreNs=%lld renderNs=%lld writeBackNs=%lld",
            unsigned(pending.frameNumber), unsigned(pending.cameraHandle), unsigned(pending.sensorFrameNumber),
            unsigned(pending.metadataSensorFrameNumber),
            static_cast<long long>(pending.imageTimestampNs),
            static_cast<long long>(pending.exposureStartTimestampNs),
            static_cast<long long>(pending.frame.exposureNs),
            static_cast<unsigned long long>(sequence),
            int(path), int(coreStatus), int(fallbackReason), degraded ? 1 : 0,
            int(renderer), int(gpuStatus),
            static_cast<unsigned long long>(haveStats ? stats.gyroEvents : 0),
            static_cast<unsigned long long>(haveStats ? stats.engineDelivered : 0),
            static_cast<unsigned long long>(haveStats ? stats.engineFailures : 0),
            haveStats ? stats.lastEngineError : -ENODEV,
            haveStats ? stats.lastError : -ENODEV,
            gyroDeltaValid ? 1 : 0,
            static_cast<long long>(gyroDeltaValid ? gyroDeltaNs : 0),
            int(addGyroFailures), haveStats ? 1 : 0,
            static_cast<long long>(bootTime() - pending.queuedNs),
            static_cast<long long>(pending.coreTimeNs), static_cast<long long>(pending.renderTimeNs),
            static_cast<long long>(pending.writeBackTimeNs));
}
void QCamera3MmsChannel::run() {
    pthread_mutex_lock(&mLock);
    while (!mStopping) {
        unsigned index = kBuffers;
        for (unsigned i = 0; i < kBuffers; ++i)
            if (mPending[i].active && (index == kBuffers || mPending[i].order < mPending[index].order)) index = i;
        int64_t now = bootTime();
        if (index < kBuffers) {
            Pending &head = mPending[index];
            bool timeout = now - head.queuedNs >= mRetention.captureWaitNs;
            if (head.failure || timeout || (head.imageReady && (!head.enabled || head.metadataReady))) {
                Pending job = head;
                pthread_mutex_unlock(&mLock);
                int32_t status;
                if (job.failure) {
                    status = job.failure;
                } else if (timeout) {
                    // Metadata late only: deliver un-stabilised instead of an ERROR buffer.
                    status = job.imageReady
                            ? outputPassthrough(job, -ETIMEDOUT) : -ETIMEDOUT;
                } else {
                    status = output(job, now);
                }
                pthread_mutex_lock(&mLock);
                if (mStopping) break;
                head.enqueued = job.enqueued;
                // timeoutFrame can fail this request while processing runs without mLock.
                if (head.failure) status = head.failure;
                if (status != -EAGAIN) {
                    if (status) ALOGE("vstab reject frame=%u camera=%u sensorFrame=%u metadataSensorFrame=%u slot=%u status=%d "
                            "imageReady=%d metadataReady=%d sourceFailure=%d queuedNs=%lld "
                            "nowNs=%lld imageNs=%lld metadataNs=%lld exposureNs=%lld zoom=%f "
                            "enqueued=%d enabled=%d",
                            unsigned(job.frameNumber), unsigned(job.cameraHandle), unsigned(job.sensorFrameNumber),
                            unsigned(job.metadataSensorFrameNumber), index,
                            int(status), head.imageReady, head.metadataReady, int(head.failure),
                            static_cast<long long>(job.queuedNs), static_cast<long long>(now),
                            static_cast<long long>(job.imageTimestampNs),
                            static_cast<long long>(job.exposureStartTimestampNs),
                            static_cast<long long>(job.frame.exposureNs), double(job.frame.zoom),
                            job.enqueued, job.enabled);
                    // Release the frame without resetting the sensor feed.
                    if (status) mMms.discard(job.frameNumber);
                    buffer_handle_t *buffer = head.buffer;
                    uint32_t frameNumber = head.frameNumber;
                    const int outputIndex = head.outputIndex;
                    mInputBusy[index] = !head.imageReady;
                    head = {};
                    mOutputMemory.markFrameNumber(outputIndex, -1);
                    if (!mInputBusy[index]) mOutputMemory.unregisterBuffer(outputIndex);
                    pthread_mutex_unlock(&mLock);
                    if (status) recordVstabDiagnostics(QCamera3GyroVstab::PATH_NONE,
                            status, 0, status, 0, 0, frameNumber);
                    issueChannelCb(buffer, frameNumber, status ? CAMERA3_BUFFER_STATUS_ERROR : CAMERA3_BUFFER_STATUS_OK);
                    pthread_mutex_lock(&mLock);
                    continue;
                }
            }
        }
        struct timespec deadline;
        clock_gettime(CLOCK_REALTIME, &deadline);
        deadline.tv_nsec += 10000000;
        if (deadline.tv_nsec >= 1000000000) { ++deadline.tv_sec; deadline.tv_nsec -= 1000000000; }
        pthread_cond_timedwait(&mCondition, &mLock, &deadline);
    }
    pthread_mutex_unlock(&mLock);
}
} // namespace qcamera
