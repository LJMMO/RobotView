#include <windows.h>

/* pcl_iod.dll imports OpenNI2 at load time. PLY reading never calls these.
   Each export returns 0 so an accidental call looks like a failed OpenNI status
   or a null pointer, and does not require the OpenNI driver pack. */
#define STUB(name) __declspec(dllexport) long long name(void) { return 0; }

STUB(oniUnregisterDeviceCallbacks)
STUB(oniRegisterDeviceCallbacks)
STUB(oniReleaseDeviceList)
STUB(oniGetDeviceList)
STUB(oniStreamIsPropertySupported)
STUB(oniStreamGetProperty)
STUB(oniStreamSetProperty)
STUB(oniStreamRegisterNewFrameCallback)
STUB(oniStreamStop)
STUB(oniStreamStart)
STUB(oniStreamGetSensorInfo)
STUB(oniStreamDestroy)
STUB(oniDeviceIsImageRegistrationModeSupported)
STUB(oniDeviceGetProperty)
STUB(oniDeviceSetProperty)
STUB(oniDeviceDisableDepthColorSync)
STUB(oniDeviceEnableDepthColorSync)
STUB(oniDeviceCreateStream)
STUB(oniDeviceGetInfo)
STUB(oniDeviceGetSensorInfo)
STUB(oniDeviceClose)
STUB(oniDeviceGetDepthColorSyncEnabled)
STUB(oniDeviceOpen)
STUB(oniGetExtendedError)
STUB(oniInitialize)
STUB(oniFrameRelease)
STUB(oniFrameAddRef)
STUB(oniDeviceIsCommandSupported)
STUB(oniDeviceIsPropertySupported)
STUB(oniStreamReadFrame)

BOOL WINAPI DllMain(HINSTANCE instance, DWORD reason, LPVOID reserved)
{
    (void)instance;
    (void)reason;
    (void)reserved;
    return TRUE;
}
