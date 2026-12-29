using UnrealBuildTool;

// The engine-independent library, compiled as an ordinary module.
// tools/package_unreal.py copies its headers into Public/ and its sources into Private/Core/.
public class FlightweaveCore : ModuleRules
{
	public FlightweaveCore(ReadOnlyTargetRules Target) : base(Target)
	{
		// The library needs C++20, also in projects whose own standard is older.
		CppStandard = CppStandardVersion.Cpp20;

		// No engine headers are forced into the library, and its arithmetic is not
		// rearranged, so results match the standalone build.
		PCHUsage = PCHUsageMode.NoPCHs;
		FPSemantics = FPSemanticsMode.Precise;
		bEnableExceptions = false;
		bUseRTTI = false;

		// One translation unit per source file. Several of the library's sources define
		// helpers of the same name in their own unnamed namespaces (any_perpendicular,
		// has_goal, Named, name_of), which is fine apart and a redefinition when UBT merges
		// the files. unreal/tests builds the packaged sources the same way, file by file.
		bUseUnity = false;

		PublicDependencyModuleNames.Add("Core");

		// The library marks its functions FLIGHTWEAVE_API. UBT only makes up a macro for
		// each module's own name, and no module here is called "Flightweave", so
		// FLIGHTWEAVE_API is free to be pointed at this module's export macro. That is why
		// the plugin's main module is FlightweaveRuntime.
		PublicDefinitions.Add("FLIGHTWEAVE_API=FLIGHTWEAVECORE_API");

		// Every module must agree on these: they size flightweave::Memory.
		// package_unreal.py --max-agents / --max-groups changes them.
		PublicDefinitions.Add("FLIGHTWEAVE_MAX_AGENTS=256");
		PublicDefinitions.Add("FLIGHTWEAVE_MAX_GROUPS=32");
	}
}
