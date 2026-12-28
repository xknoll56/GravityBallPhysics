// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "GBSimulation.h"
#include "GB_WorldManager.generated.h"

USTRUCT(BlueprintType)
struct FGBVector3
{
	GENERATED_BODY()

public:
	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float x = 0.0f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float y = 0.0f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float z = 0.0f;

	FGBVector3()
	{
		this->x = 0.0f;
		this->y = 0.0f;
		this->z = 0.0f;
	}
	FGBVector3(float x, float y, float z)
	{
		this->x = x;
		this->y = y;
		this->z = z;
	}

	GBVector3 toGBVector()
	{
		return GBVector3(x, y, z);
	}

	static FGBVector3 fromFVector(FVector vec)
	{
		FGBVector3 outVec;
		outVec.x = vec.X;
		outVec.y = vec.Y;
		outVec.z = vec.Z;
		return outVec;
	}

	static FGBVector3 fromGBVector(GBVector3 vec)
	{
		FGBVector3 outVec;
		outVec.x = vec.x;
		outVec.y = vec.y;
		outVec.z = vec.z;
		return outVec;
	}

};

USTRUCT(BlueprintType)
struct FGBQuaternion
{
	GENERATED_BODY()

public:
	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float w = 0.0f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float x = 0.0f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float y = 0.0f;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	float z = 0.0f;



	static FGBQuaternion fromGBQuaternion(GBQuaternion q)
	{
		FGBQuaternion outQ;
		outQ.w = q.w;
		outQ.x = q.x;
		outQ.y = q.y;
		outQ.z = q.z;
		return outQ;
	}

	GBQuaternion toGBQuat()
	{
		return GBQuaternion(w, x, y, z);
	}

	static FGBQuaternion fromFVector(FQuat q)
	{
		FGBQuaternion outQ;
		outQ.w = q.W;
		outQ.x = q.X;
		outQ.y = q.Y;
		outQ.z = q.Z;
		return outQ;
	}
};

USTRUCT(BlueprintType)
struct FGBAABB
{
	GENERATED_BODY()

public:
	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	FGBVector3 min;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	FGBVector3 max;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	FGBVector3 center;

	UPROPERTY(BlueprintReadWrite, EditAnywhere)
	FGBVector3 halfExtents;

	static FGBAABB fromGBAABB(GBAABB gbaabb)
	{
		FGBAABB aabb;
		aabb.center = FGBVector3::fromGBVector(gbaabb.center);
		aabb.halfExtents = FGBVector3::fromGBVector(gbaabb.halfExtents);
		aabb.min = FGBVector3::fromGBVector(gbaabb.low());
		aabb.max = FGBVector3::fromGBVector(gbaabb.high());
		return aabb;
	}

	GBAABB toGBAABB()
	{
		GBAABB _aabb(center.toGBVector(), halfExtents.toGBVector());
		return _aabb;
	}

	FGBAABB()
	{
		center = FGBVector3( 0,0,0 );
		halfExtents = FGBVector3(0.5,0.5,0.5 );
		min = FGBVector3( center.x - halfExtents.x, center.y - halfExtents.y, center.z - halfExtents.z );
		max = FGBVector3( center.x + halfExtents.x, center.y + halfExtents.y, center.z + halfExtents.z );
	}

	FGBAABB(FGBVector3 _center, FGBVector3 _halfExtents)
	{
		center = _center;
		halfExtents = _halfExtents;
		min = FGBVector3( center.x - halfExtents.x, center.y - halfExtents.y, center.z - halfExtents.z );
		max = FGBVector3( center.x + halfExtents.x, center.y + halfExtents.y, center.z + halfExtents.z );
	}

};

USTRUCT(BlueprintType)
struct FGBManifold
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly)
	TArray<FGBVector3> contactPoints;

	UPROPERTY(BlueprintReadOnly)
	TArray<FGBVector3> normals;

	UPROPERTY(BlueprintReadOnly)
	TArray<float> depths;

	UPROPERTY(BlueprintReadOnly)
	FGBVector3 normal;

	UPROPERTY(BlueprintReadOnly)
	int numContacts;

	UPROPERTY(BlueprintReadOnly)
	UGB_BodyComponent* thisBodyComponent;

	UPROPERTY(BlueprintReadOnly)
	TArray<UGB_ColliderComponent*> thisBodyCollidersComponents;


	GBBody* thisBody;
	GBBody* otherBody;


	static FGBManifold fromGBManifold(const GBManifold& manifold, GBBody* otherBody)
	{
		FGBManifold blueprintManifold;

		for (int i = 0; i < manifold.numContacts; i++)
		{
			GBContact contact = manifold.contacts[i];
			blueprintManifold.contactPoints.Add(FGBVector3::fromGBVector(contact.position));
			blueprintManifold.normals.Add(FGBVector3::fromGBVector(contact.normal));
			blueprintManifold.depths.Add(contact.distance);
		}
		blueprintManifold.numContacts = manifold.numContacts;
		blueprintManifold.normal = FGBVector3::fromGBVector(manifold.normal);

		blueprintManifold.thisBody = manifold.getOtherBody(otherBody);
		blueprintManifold.otherBody = otherBody;

		return blueprintManifold;
	}
};


DECLARE_DYNAMIC_DELEGATE_TwoParams(
	FGBEnterCallback,
	AActor*, otherActor,
	const FGBManifold&, manifold
);
class UGB_WorldSubsystem;
UCLASS()
class GRAVITYBALLPHYSICS_API AGB_WorldManager : public APawn
{
	GENERATED_BODY()
	
public:	
	// Sets default values for this actor's properties
	AGB_WorldManager();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

	virtual void PostInitializeComponents() override;

private:
	TSubclassOf<AActor> bodyActorClass;

	TSubclassOf<AActor> boxColliderActor;

	TSubclassOf<AActor> sphereColliderActor;

	TSubclassOf<AActor> capsuleColliderActor;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	UPROPERTY(BlueprintReadOnly, Transient, Category = "GravityBall")
	TObjectPtr<UGB_WorldSubsystem> worldSubsystem = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	bool updateSimulationActors = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite)
	bool debugDrawActors = false;

	UFUNCTION(BlueprintCallable)
	void gravityBallAddEnterListener(UGB_BodyComponent* pBodyComponent, FGBEnterCallback callback);

	UFUNCTION(BlueprintCallable)
	void gravityBallAddStayListener(UGB_BodyComponent* pBodyComponent, FGBEnterCallback callback);

	UFUNCTION(BlueprintCallable)
	void gravityBallAddExitListener(UGB_BodyComponent* pBodyComponent, FGBEnterCallback callback);
	UFUNCTION(BlueprintCallable)
	void gravityBallSetBodyPosition(UGB_BodyComponent* pBodyComponent, FVector position);
	UFUNCTION(BlueprintCallable)
	TArray<AActor*> gravityBallGetColliderActors(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	void gravityBallSetBodyRotation(UGB_BodyComponent* pBodyComponent, FQuat rotation);
	UFUNCTION(BlueprintCallable)
	FVector gravityBallGetBodyPosition(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	FQuat gravityBallGetBodyRotation(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	int gravityBallGetHasStaticAttachment(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	void gravityBallWake(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	void gravityBallSleep(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	void gravityBallAddImpulseForce(UGB_BodyComponent* pBodyComponent, FGBVector3 impulse);
	UFUNCTION(BlueprintCallable)
	void gravityBallAddImpulseTorque(UGB_BodyComponent* pBodyComponent, FGBVector3 torque);

	UFUNCTION(BlueprintCallable)
	void gravityBallSetBodyTransform(UGB_BodyComponent* pBodyComponent, FTransform transform);

	UFUNCTION(BlueprintCallable)
	void gravityBallSetBodyVelocity(UGB_BodyComponent* pBodyComponent, FGBVector3 velocity);
	UFUNCTION(BlueprintCallable)
	void gravityBallWaitToSleep(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	int gravityBallBodyIsSleeping(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	void gravityBallBodySetSleeping(UGB_BodyComponent* pBodyComponent);
	UFUNCTION(BlueprintCallable)
	void gravityBallBodySetIsKinematic(UGB_BodyComponent* pBodyComponent, int value, bool usesGravity = true);

	UFUNCTION(BlueprintCallable)
	void gravityBallResetBody(UGB_BodyComponent* pBodyComponent);

	UFUNCTION(BlueprintCallable)
	FGBVector3 gravityBallMakeVector3(float x = 0.0f, float y = 0.0f, float z = 0.0f);
	UFUNCTION(BlueprintCallable)
	FGBAABB gravityBallMakeAABB(FGBVector3 center, FGBVector3 halfExtents);

	UFUNCTION(BlueprintCallable)
	FGBQuaternion gravityBallMakeQuaternion(float w = 1.0f, float x = 0.0f, float y = 0.0f, float z = 0.0f);

	UFUNCTION(BlueprintCallable)
	FGBQuaternion gravityBallMakeQuaternionFromAngleAxis(FGBVector3 axis, float angle);

	UFUNCTION(BlueprintCallable)
	FGBQuaternion gravityBallMakeQuaternionFromEulerAngles(FGBVector3 eulerAngles);

	UFUNCTION(BlueprintCallable)
	FGBQuaternion gravityBallMakeQuaternionLookAt(FGBVector3 eye, FGBVector3 target, FGBVector3 up);

	UFUNCTION(BlueprintCallable)
	TArray<UGB_BodyComponent*> gravityBallGetBodiesFromTag(FString tag);
	UFUNCTION(BlueprintCallable)
	TArray<UGB_ColliderComponent*> gravityBallGetBodyCollidersFromTag(UGB_BodyComponent* pBodyComponent, FString tag);
	UFUNCTION(BlueprintCallable)
	void gravityBallAttachCapsuleAsBallJoint(UGB_BodyComponent* pBodyRoot, UGB_BodyComponent* pAttachmentChildBody, AActor* pAttchmentChildColliderActor);


	UFUNCTION(BlueprintCallable)
	void gravityBallSetBodyAngularVelocity(UGB_BodyComponent* pBodyComponent, FVector angularVelocity);

	UFUNCTION(BlueprintCallable)
	UGB_BodyComponent* gravityBallGetValidActorBodyComponent(AActor* pBodyActor);

	UFUNCTION(BlueprintImplementableEvent, Category = "GravityBall")
	void lateInit();

	void configureActorClasses();

};
