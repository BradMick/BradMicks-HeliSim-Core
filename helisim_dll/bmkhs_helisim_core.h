#ifndef BMKHS_HELISIM_CORE_H
#define BMKHS_HELISIM_CORE_H

//What a pack calls. C linkage, so the names are not mangled.
#ifdef BMKHS_HELISIM_CORE_EXPORTS
#define BMKHS_API extern "C" __declspec(dllexport)
#else
#define BMKHS_API extern "C" __declspec(dllimport)
#endif

//heli is the caller's own number for an aircraft. Each number is a separate helicopter.
BMKHS_API void coreInit(int heli);
BMKHS_API void coreConfig(int heli, const char* config);
BMKHS_API void coreUpdate(int heli, double deltaTime);
BMKHS_API const char* coreConfigErrors(int heli);

#endif
