// NEVER COMPILED AGAINST UNREAL. A sketch written from the engine's documented API; see
// unreal/README.md for what was and was not built and tested.
#pragma once

#include "Components/ActorComponent.h"
#include "CoreMinimal.h"
#include "FlightweaveAgentComponent.generated.h"

THIRD_PARTY_INCLUDES_START
#include "flightweave/guidance.h"
#include "flightweave/snapshot.h"
THIRD_PARTY_INCLUDES_END

class UFlightweaveSubsystem;
class UPrimitiveComponent;

/** What the pilot of one body should do this frame. Lengths in cm, world axes. */
USTRUCT(BlueprintType)
struct FLIGHTWEAVERUNTIME_API FFlightweavePilotOrder
{
	GENERATED_BODY()

	/** False: flightweave does not fly this body now. Leave it to whoever does. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	bool bControlled = false;

	/** False: apply no force, keep the inertia. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	bool bThrust = false;

	/** True: keep the control point on Location, which moves at Velocity. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	bool bStation = false;

	/** cm/s: the velocity to have now. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	FVector Velocity = FVector::ZeroVector;

	/** cm/s^2: its rate of change. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	FVector Acceleration = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	FVector Location = FVector::ZeroVector;

	/** cm/s^2. The pilot must stay below it. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	double MaxAcceleration = 0;

	/** For a pilot that only takes a velocity: Velocity, plus the closing term of a station. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	FVector TrackingVelocity = FVector::ZeroVector;

	/** The order ran out and this is its braking branch: coordination is late. */
	UPROPERTY(BlueprintReadOnly, Category = "Flightweave")
	bool bExpired = false;
};

/**
 * Makes its actor one flightweave agent. Put it on every independently flown body; the world's
 * UFlightweaveSubsystem reads them all in one snapshot and gives each its order back.
 * The body is the actor's root primitive, which must simulate physics.
 */
UCLASS(ClassGroup = (Flightweave), meta = (BlueprintSpawnableComponent))
class FLIGHTWEAVERUNTIME_API UFlightweaveAgentComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UFlightweaveAgentComponent();

	/** Persistent and unique among agents. Never reuse the id of a body that is still alive. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave", meta = (ClampMin = "0"))
	int64 AgentId = 0;

	/** The group this agent belongs to; negative for none. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	int64 GroupId = -1;

	/** Off: moving but not ours to steer right now. It becomes traffic that never yields. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	bool bIndependentlyFlown = true;

	/** cm. A sphere about the actor's origin that contains the whole body. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave", meta = (ClampMin = "1"))
	double Radius = 100;

	/** cm/s, cm/s^2, cm/s^2. What the body can really do, conservatively. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave|Ability")
	double MaxSpeed = 2000;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave|Ability")
	double MaxAcceleration = 400;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave|Ability")
	double MaxBraking = 400;

	/** s. How long the pilot takes to swing its thrust to a new demand. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave|Ability")
	double ResponseTime = 0.2;

	/** Berth in the group's frame, cm along the frame's axes. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	bool bHasSlot = false;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave", meta = (EditCondition = "bHasSlot"))
	FVector Slot = FVector::ZeroVector;

	/** Hand orders to a UJetselectFlightComputerComponent on the same actor, if there is one. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flightweave")
	bool bDriveJetselect = true;

	/** What to fly right now. Changes every frame; read it every frame. */
	UFUNCTION(BlueprintPure, Category = "Flightweave")
	FFlightweavePilotOrder GetPilotOrder() const { return PilotOrder; }

	/** "Valid", "Waiting", "Blocked", ... and why, for the last order. */
	UFUNCTION(BlueprintPure, Category = "Flightweave")
	FString GetStatusText() const;

	// For the subsystem.
	bool FillAgent(flightweave::Agent& OutAgent) const;
	void ReceiveOrder(const flightweave::Guidance& NewOrder, double NewCoordinationPeriod);
	const flightweave::Guidance& GetOrder() const { return Order; }
	bool HasOrder() const { return bHasOrder; }

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
	UPrimitiveComponent* Body() const;
	UFlightweaveSubsystem* Subsystem() const;

	flightweave::Guidance Order{};
	bool bHasOrder = false;
	double CoordinationPeriod = 0;
	double SecondsSinceOrder = 0;
	FFlightweavePilotOrder PilotOrder;

	// For the feedback of the next snapshot: the velocity when the order arrived.
	FVector VelocityAtOrder = FVector::ZeroVector;
	bool bSaturated = false;
};
