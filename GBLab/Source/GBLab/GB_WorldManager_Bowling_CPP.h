// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GB_WorldManager.h"
#include "Camera/CameraComponent.h"
#include "InputCoreTypes.h"
#include "GB_WorldManager_Bowling_CPP.generated.h"

/**
 * 
 */
UCLASS()
class GBLAB_API AGB_WorldManager_Bowling_CPP : public AGB_WorldManager
{
	GENERATED_BODY()
	
	AGB_WorldManager_Bowling_CPP();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

	void PostInitializeComponents() override;

public:
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	UPROPERTY(VisibleAnywhere)
	USceneComponent* SceneRoot;

	UPROPERTY(VisibleAnywhere)
	UCameraComponent* mainCamera;

private:
	std::vector<GBBody*> pinBodies;
	std::vector<GBVector3> pinInitPositions;
	GBBody* pBallBody;
	AActor* pBallBodyActor;
	GBBody* floorBody;
	std::vector<bool> pinsReset;
	std::unordered_map<GBBody*, int> pinBodyIndexes;

	void OnFloorEnter(const GBManifold& manifold, GBBody* pOther);
};
