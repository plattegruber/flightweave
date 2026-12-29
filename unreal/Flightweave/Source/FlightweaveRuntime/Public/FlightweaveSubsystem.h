// NEVER COMPILED AGAINST UNREAL. A sketch written from the engine's documented API; see
// unreal/README.md for what was and was not built and tested.
#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "FlightweaveSubsystem.generated.h"

THIRD_PARTY_INCLUDES_START
#include "FlightweaveUnits.h"
#include "flightweave/flightweave.h"
THIRD_PARTY_INCLUDES_END

class UFlightweaveAgentComponent;

FLIGHTWEAVERUNTIME_API DECLARE_LOG_CATEGORY_EXTERN(LogFlightweave, Log, All);

/** Where a group is going: a place, or an actor it follows. */
USTRUCT(BlueprintType)
struct FLIGHTWEAVERUNTIME_API FFlightweaveGroupTarget
{
	GENERATED_BODY()

	/** If set, the group's frame is this actor's root body, sampled every tick. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	TWeakObjectPtr<AActor> Leader;

	/** Otherwise this place, cm, world. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	FVector Location = FVector::ZeroVector;

	/** Slots are tracked all the time (a formation) instead of only at the end (a school). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	bool bFormation = false;
};

/**
 * One coordinated decision for every agent of every group in the world, at a fixed rate.
 *
 * Each coordination tick: read every registered agent, every group target and every contact
 * into ONE flightweave::Snapshot, call flightweave::step ONCE, and hand each agent its order.
 * Groups are never stepped separately; two groups that cross are only kept apart because they
 * are in the same snapshot.
 */
UCLASS()
class FLIGHTWEAVERUNTIME_API UFlightweaveSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	/** s. The coordination period; fixed for the life of the world. */
	double Period = 0.05;

	/** Seed of every tie-break. Same seed and same inputs, same decisions. */
	uint64 Seed = 1;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	bool bDrawDebug = false;

	/** Gives a group its target, or a new one. */
	UFUNCTION(BlueprintCallable, Category = "Flightweave")
	void SetGroupTarget(int64 GroupId, const FFlightweaveGroupTarget& Target);

	UFUNCTION(BlueprintCallable, Category = "Flightweave")
	void RemoveGroup(int64 GroupId);

	/** Something that is not an agent and must be kept clear of: a sphere about the actor's origin, cm. */
	UFUNCTION(BlueprintCallable, Category = "Flightweave")
	void AddContact(AActor* Actor, double Radius, bool bMoves);

	UFUNCTION(BlueprintCallable, Category = "Flightweave")
	void RemoveContact(AActor* Actor);

	/**
	 * Moves flightweave's reference frame: a new origin (cm, world) and frame velocity (cm/s).
	 * Cached state is moved with it, in the same call. Use it to keep numbers small far from
	 * the world origin, or to ride along with a fleet.
	 */
	UFUNCTION(BlueprintCallable, Category = "Flightweave")
	void RebaseFrame(FVector NewOrigin, FVector NewVelocity);

	/** False while the last tick was rejected; agents then fly out their previous orders. */
	UFUNCTION(BlueprintPure, Category = "Flightweave")
	bool WasLastTickCommitted() const { return LastResult.committed; }

	const flightweave_unreal::WorldFrame& GetFrame() const { return Frame; }
	const flightweave::Result& GetLastResult() const { return LastResult; }

	void Register(UFlightweaveAgentComponent* Agent);
	void Unregister(UFlightweaveAgentComponent* Agent);

	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;

private:
	struct FGroup
	{
		FFlightweaveGroupTarget Target;
		uint32 Revision = 0;
	};
	struct FContact
	{
		TWeakObjectPtr<AActor> Actor;
		double Radius = 0;
		bool bMoves = false;
	};

	void Coordinate(flightweave::Tick TickIndex);
	void Reserve();
	void DrawDebug() const;
	void OnWorldOriginShifted(UWorld* World, FIntVector OldOrigin, FIntVector NewOrigin);

	TArray<TWeakObjectPtr<UFlightweaveAgentComponent>> Agents;
	TMap<int64, FGroup> Groups;
	TArray<FContact> Contacts;

	flightweave_unreal::WorldFrame Frame;
	flightweave::Config Config;
	// flightweave::Memory is large and fixed in size: two of them, allocated once, swapped
	// after every committed tick.
	TUniquePtr<flightweave::Memory> Previous;
	TUniquePtr<flightweave::Memory> Next;
	flightweave::Workspace Workspace;
	flightweave::Limits Limits;
	TArray<std::byte> WorkspaceStorage;

	// Reused every tick; nothing is allocated once they have grown to the scene's size.
	TArray<flightweave::Agent> SnapshotAgents;
	TArray<UFlightweaveAgentComponent*> SnapshotComponents;
	TArray<flightweave::Group> SnapshotGroups;
	TArray<flightweave::Contact> SnapshotContacts;
	TArray<flightweave::Guidance> Orders;

	double Time = 0;
	flightweave::Tick LastTick = 0;
	bool bStepped = false;
	flightweave::Result LastResult;
	FDelegateHandle OriginShiftHandle;
};
