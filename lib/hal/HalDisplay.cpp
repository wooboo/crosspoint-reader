#include <HalDisplay.h>
#include <HalGPIO.h>

// Global HalDisplay instance
HalDisplay display;

#define SD_SPI_MISO 7

HalDisplay::HalDisplay() : einkDisplay(EPD_SCLK, EPD_MOSI, EPD_CS, EPD_DC, EPD_RST, EPD_BUSY) {}

HalDisplay::~HalDisplay() {}

HalDisplay::Controller HalDisplay::getController() const { return BoardConfig::ACTIVE.displayController; }

void HalDisplay::begin(bool seamless) {
  // Set X3-specific panel mode before initializing.
  if (gpio.deviceIsX3()) {
    einkDisplay.setDisplayX3();
  }

#if FREEINK_DEVICE_M5
  // The panel shares its SPI bus with the SD card. EpdBus::beginTxn() raises the SD
  // chip select before it waits for the bus lock, which cuts off a card write running
  // in another task. Hide the pin from the bus: SdFat already keeps it high between
  // its own locked transfers.
  const auto sdCs = BoardConfig::ACTIVE.sd.cs;
  BoardConfig::ACTIVE.sd.cs = BoardConfig::PIN_UNASSIGNED;
  einkDisplay.begin();
  BoardConfig::ACTIVE.sd.cs = sdCs;
  einkDisplay.setFullRefreshCompletesWaveform(true);
#else
  einkDisplay.begin();
#endif

  if (seamless) {
    // Defuse the SDK's X3 _x3InitialFullSyncsRemaining counter (no-op on X4)
    // so the first paint isn't promoted to FULL (~770ms). Skips the wakeup-
    // gated requestResync() below for the same reason.
    einkDisplay.skipInitialResync();
    return;
  }
  // Request resync after specific wakeup events to ensure clean display state.
  const auto wakeupReason = gpio.getWakeupReason();
  if (wakeupReason == HalGPIO::WakeupReason::PowerButton || wakeupReason == HalGPIO::WakeupReason::AfterFlash ||
      wakeupReason == HalGPIO::WakeupReason::Other) {
    einkDisplay.requestResync();
  }
}

void HalDisplay::clearScreen(uint8_t color) const { einkDisplay.clearScreen(color); }

void HalDisplay::drawImage(const uint8_t* imageData, uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                           bool fromProgmem) const {
  einkDisplay.drawImage(imageData, x, y, w, h, fromProgmem);
}

#if FREEINK_DEVICE_M5
namespace {
// Refreshes cut short since the last complete waveform. Kept in RTC memory because a
// sleep or a silent restart does not clean the panel.
constexpr uint32_t CUT_REFRESH_MAGIC = 0x43555431;
constexpr uint32_t MAX_CUT_REFRESHES = 9;  // the tenth may be complete
RTC_NOINIT_ATTR uint32_t cutRefreshMagic;
RTC_NOINIT_ATTR uint32_t cutRefreshCount;

// Fast and Half cut the color waveform short. That leaves ghosts and a charge on the
// pixels, which only the complete ~16 s waveform removes: use it for a scheduled
// cleanup (Half) once enough cut refreshes have run.
HalDisplay::RefreshMode scheduleCompleteWaveform(HalDisplay::RefreshMode mode) {
  if (cutRefreshMagic != CUT_REFRESH_MAGIC) {
    cutRefreshMagic = CUT_REFRESH_MAGIC;
    cutRefreshCount = MAX_CUT_REFRESHES;  // unknown panel state after power loss
  }
  if (mode == HalDisplay::HALF_REFRESH && cutRefreshCount >= MAX_CUT_REFRESHES) mode = HalDisplay::FULL_REFRESH;
  cutRefreshCount = mode == HalDisplay::FULL_REFRESH ? 0 : cutRefreshCount + 1;
  return mode;
}
}  // namespace
#endif

EInkDisplay::RefreshMode convertRefreshMode(HalDisplay::RefreshMode mode) {
#if FREEINK_DEVICE_M5
  mode = scheduleCompleteWaveform(mode);
#endif
  switch (mode) {
    case HalDisplay::FULL_REFRESH:
      return EInkDisplay::FULL_REFRESH;
    case HalDisplay::HALF_REFRESH:
      return EInkDisplay::HALF_REFRESH;
    case HalDisplay::FAST_REFRESH:
    default:
      return EInkDisplay::FAST_REFRESH;
  }
}

void HalDisplay::displayBuffer(HalDisplay::RefreshMode mode, bool turnOffScreen) {
  if (gpio.deviceIsX3() && mode == RefreshMode::HALF_REFRESH) {
    einkDisplay.requestResync(1);
  }

  einkDisplay.displayBuffer(convertRefreshMode(mode), turnOffScreen);
}

void HalDisplay::displayWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool turnOffScreen) {
  // X4 UC8279 limits the scan. UC8179 Pro/Classic and A4 hold unchanged pixels.
  const auto controller = getController();
  if ((controller == Controller::UC8279 && !gpio.deviceIsX3()) ||
      (controller == Controller::UC8179 && (BoardConfig::isX4Pro() || BoardConfig::isX4Classic())) ||
      BoardConfig::isEegoA4()) {
    einkDisplay.displayWindow(x, y, w, h, turnOffScreen);
    return;
  }
  displayBuffer(FAST_REFRESH, turnOffScreen);
}

void HalDisplay::displayBufferAsync(HalDisplay::RefreshMode mode) {
  if (gpio.deviceIsX3() && mode == RefreshMode::HALF_REFRESH) {
    einkDisplay.requestResync(1);
  }

  einkDisplay.displayBufferAsyncNoShadow(convertRefreshMode(mode));
}

void HalDisplay::waitRefreshComplete() { einkDisplay.waitRefreshComplete(); }

bool HalDisplay::supportsAsyncRefresh() const { return einkDisplay.supportsAsyncRefresh(); }

HalDisplay::GrayscaleCapabilities HalDisplay::grayscaleCapabilities(GrayscaleMode mode) const {
  return einkDisplay.grayscaleCapabilities(mode);
}

void HalDisplay::setInverted(bool inverted) { einkDisplay.setInverted(inverted); }

bool HalDisplay::isInverted() const { return einkDisplay.isInverted(); }

void HalDisplay::deepSleep() { einkDisplay.deepSleep(); }

void HalDisplay::controllerIdle() { einkDisplay.controllerIdle(); }

uint8_t* HalDisplay::getFrameBuffer() const { return einkDisplay.getFrameBuffer(); }

uint8_t* HalDisplay::lendFrameBufferStorage(uint32_t* sizeOut) { return einkDisplay.lendBuildStorage(sizeOut); }

void HalDisplay::returnFrameBufferStorage() { einkDisplay.returnBuildStorage(); }

bool HalDisplay::displayGrayscaleBase(GrayscaleMode mode, RefreshMode fallback, bool turnOffScreen) {
  if (gpio.deviceIsX3() && fallback == HALF_REFRESH) einkDisplay.requestResync();
  return einkDisplay.displayGrayscaleBase(mode, static_cast<EInkDisplay::RefreshMode>(fallback), turnOffScreen);
}

void HalDisplay::displayGrayscaleBase(RefreshMode fallback, bool turnOffScreen) {
  // X3: a HALF fallback means the caller wants a clean base (e.g. the sleep
  // cover, a full-screen swap from arbitrary prior content). Without this, the
  // X3 grayscale base takes its gentle differential happy path and the prior
  // home/reader frame ghosts through the soft aa_pre_bw_mid waveform. Forcing a
  // resync makes displayGrayscaleBase clear first, matching displayBuffer(HALF).
  // The reader's FAST path is deliberately left on the differential path so
  // per-page grayscale stays cheap.
  if (gpio.deviceIsX3() && fallback == RefreshMode::HALF_REFRESH) {
    einkDisplay.requestResync(1);
  }

  einkDisplay.displayGrayscaleBase(convertRefreshMode(fallback), turnOffScreen);
}

void HalDisplay::preconditionGrayscale() { einkDisplay.preconditionGrayscale(); }

void HalDisplay::preconditionGrayscale(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  einkDisplay.preconditionGrayscale(x, y, w, h);
}

void HalDisplay::copyGrayscaleLsbBuffers(const uint8_t* lsbBuffer) { einkDisplay.copyGrayscaleLsbBuffers(lsbBuffer); }

void HalDisplay::copyGrayscaleMsbBuffers(const uint8_t* msbBuffer) { einkDisplay.copyGrayscaleMsbBuffers(msbBuffer); }

void HalDisplay::cleanupGrayscaleBuffers(const uint8_t* bwBuffer) { einkDisplay.cleanupGrayscaleBuffers(bwBuffer); }
void HalDisplay::setGlassFrame(const uint8_t* bwBuffer) { einkDisplay.setGlassFrame(bwBuffer); }

void HalDisplay::displayGrayBuffer(bool turnOffScreen) {
  // Without a gray waveform the SDK would show the frame buffer, which holds a gray mask here.
  if (!HAS_GRAY) return;
  einkDisplay.displayGrayBuffer(turnOffScreen);
}

void HalDisplay::displayGrayBuffer(bool turnOffScreen, void (*idleWork)(void* ctx), void* ctx) {
  if (!HAS_GRAY) return;
  struct IdleWork {
    void (*run)(void* ctx);
    void* ctx;
    bool ran;
  } work{idleWork, ctx, false};
  // The hook lasts for the one display call below.
  einkDisplay.setRefreshIdleHook(
      [](void* p) {
        auto* w = static_cast<IdleWork*>(p);
        w->ran = true;
        w->run(w->ctx);
      },
      &work);
  einkDisplay.displayGrayBuffer(turnOffScreen);
  if (!work.ran && einkDisplay.isRefreshPending()) idleWork(ctx);
}

void HalDisplay::writeGrayscalePlaneStrip(bool lsbPlane, const uint8_t* rows, uint16_t yStart, uint16_t numRows) {
  einkDisplay.writeGrayscalePlaneStrip(lsbPlane ? EInkDisplay::GRAY_PLANE_LSB : EInkDisplay::GRAY_PLANE_MSB, rows,
                                       yStart, numRows);
}

uint16_t HalDisplay::getDisplayWidth() const { return einkDisplay.getDisplayWidth(); }

uint16_t HalDisplay::getDisplayHeight() const { return einkDisplay.getDisplayHeight(); }

uint16_t HalDisplay::getDisplayWidthBytes() const { return einkDisplay.getDisplayWidthBytes(); }

uint32_t HalDisplay::getBufferSize() const { return einkDisplay.getBufferSize(); }
