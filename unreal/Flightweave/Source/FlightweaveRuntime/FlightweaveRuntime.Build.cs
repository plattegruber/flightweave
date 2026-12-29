using System.IO;
using UnrealBuildTool;

public class FlightweaveRuntime : ModuleRules
{
	public FlightweaveRuntime(ReadOnlyTargetRules Target) : base(Target)
	{
		CppStandard = CppStandardVersion.Cpp20;
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		// The library's inline maths is compiled here too, so use the same rules for it.
		FPSemantics = FPSemanticsMode.Precise;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"FlightweaveCore"
		});

		// Optional: hand orders to jetselect's flight computer component when the Jetselect
		// plugin sits next to this one (<Project>/Plugins/Jetselect). Without it the agent
		// component only publishes its pilot order and the game's own pilot reads it.
		bool bWithJetselect = Directory.Exists(Path.Combine(PluginDirectory, "..", "Jetselect"));
		PublicDefinitions.Add("FLIGHTWEAVE_WITH_JETSELECT=" + (bWithJetselect ? "1" : "0"));
		if (bWithJetselect)
		{
			PrivateDependencyModuleNames.Add("JetselectRuntime");
		}
	}
}
