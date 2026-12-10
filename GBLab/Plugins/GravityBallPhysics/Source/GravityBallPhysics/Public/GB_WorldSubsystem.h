// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "GBSimulation.h"
#include "GB_BodyComponent.h"
#include "Components/StaticMeshComponent.h"
#include "GB_WorldSubsystem.generated.h"

class AGB_WorldManager;
/**
 * 
 */
UCLASS()
class GRAVITYBALLPHYSICS_API  UGB_WorldSubsystem : public UWorldSubsystem
{
	GENERATED_BODY()
private:
    TSubclassOf<AActor> bodyActorClass;
    TSubclassOf<AActor> boxColliderActorClass;
    TSubclassOf<AActor> sphereColliderActorClass;
    TSubclassOf<AActor> capsuleColliderActorClass;
    TArray<UStaticMeshComponent*> sphereMeshes;

public:
    virtual void Initialize(FSubsystemCollectionBase& collection) override;
    virtual void Deinitialize() override;
    virtual void OnWorldBeginPlay(UWorld& inWorld) override;

    //virtual bool DoesSupportWorldType(EWorldType::Type worldType) const override;

    GBSimulation simulation;
    TMap<GBBody*, AActor*> bodyActorMap;
    TMap<GBBody*, UGB_BodyComponent*> bodyComponentMap;

    // Function to change actor location to GB space units
    UFUNCTION(BlueprintCallable)
    static FVector gravityBallToFVector(FVector v)
    {
        return FVector(v.X * 100.0f, v.Y * 100.0f, v.Z * 100.0f);
    }

    UFUNCTION(BlueprintCallable)
    static FVector gravityBallFVectorToGBVector(FVector v)
    {
        return FVector(v.X * 0.01f, v.Y * 0.01f, v.Z * 0.01f);
    }

    // Function to change actor rotation to Gb space units
    UFUNCTION(BlueprintCallable)
    static FQuat gravityBallToFQuat(FQuat q)
    {
        return FQuat(q.X, q.Y, q.Z, q.W);
    }

    static FVector gravityBallToFVector(GBVector3 v)
    {
        return FVector(v.x * 100.0f, v.y * 100.0f, v.z * 100.0f);
    }

    static FQuat gravityBallToFQuat(GBQuaternion q)
    {
        return FQuat(q.x, q.y, q.z, q.w);
    }

    static GBVector3 gravityBallToGBVector(FVector v)
    {
        return GBVector3(0.01f * v.X, 0.01f * v.Y, 0.01f * v.Z);
    }

    static GBQuaternion gravityBallToGBQuat(FQuat q)
    {
        return GBQuaternion(q.W, q.X, q.Y, q.Z);
    }

    AGB_WorldManager* manager = nullptr;
    bool autoSpawnManager = false;

    void updateSimulation(float dt);
    void updateSimulationActors();
    void debugDrawSimulationActors();
    void registerActorBodies();

    UFUNCTION(BlueprintCallable)
    void gravityBallDebugDrawLine(FVector point1, FVector point2, float thickness, FColor color = FColor::Green, bool gbDimensions = true);

    UFUNCTION(BlueprintCallable)
    void gravityBallDebugDrawBox(FVector position, FQuat rotation, FVector halfExtents, FColor color = FColor::Green, bool gbDimensions = true);
    
    UFUNCTION(BlueprintCallable)
    void gravityBallDebugDrawSphere(FVector position, FQuat rotation, float radius, FColor color = FColor::Green, bool gbDimensions = true);
    
    UFUNCTION(BlueprintCallable)
    void gravityBallDebugDrawCapsule(FVector position, FQuat rotation, float radius, float halfHeight, FColor color = FColor::Green, bool gbDimensions = true);

    void gravityBallDebugDrawBox(const GBBoxCollider& box, FColor color = FColor::Green);
    void gravityBallDebugDrawSphere(const GBSphereCollider& sphere, FColor color = FColor::Green);
    void gravityBallDebugDrawCapsule(const GBCapsuleCollider& capsule, FColor color = FColor::Green);

    void configureActorClasses(
        TSubclassOf<AActor> newBodyActorClass,
        TSubclassOf<AActor> newBoxColliderActorClass,
        TSubclassOf<AActor> newSphereColliderActorClass,
        TSubclassOf<AActor> newCapsuleColliderActorClass);

    UFUNCTION(BlueprintCallable)
    AActor* gravityBallAddBody(FVector position = FVector(0.0f, 0.0f, 0.0f),
        FRotator rotation = FRotator::ZeroRotator,
        float mass = 1.0f,
        bool isStatic = false,
        bool isKinematic = false,
        bool usesGravity = true,
        float dynamicFriction = 0.3f,
        bool gbDimensons = true);

    UFUNCTION(BlueprintCallable)
    AActor* gravityBallAttachBoxCollider(AActor* bodyActor,
        FVector localPos = FVector(0.0f, 0.0f, 0.0f), 
        FRotator localRotation = FRotator::ZeroRotator,
        FVector halfExtents = FVector(0.5f, 0.5f, 0.5f),
        bool gbDimensons = true);

    UFUNCTION(BlueprintCallable)
    AActor* gravityBallAttachSphereCollider(AActor* bodyActor,
        FVector localPos = FVector(0.0f, 0.0f, 0.0f),
        FRotator localRotation = FRotator::ZeroRotator,
        float radius = 0.5f,
        bool gbDimensons = true);

    UFUNCTION(BlueprintCallable)
    AActor* gravityBallAttachCapsuleCollider(AActor* bodyActor,
        FVector localPos = FVector(0.0f, 0.0f, 0.0f),
        FRotator localRotation = FRotator::ZeroRotator,
        float radius = 0.5f,
        float halfHeight = 0.5f,
        bool gbDimensons = true);
};
