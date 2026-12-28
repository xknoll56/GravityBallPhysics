// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GB_WorldManager.h"
#include "GB_WorldManager_Test.generated.h"

/**
 * 
 */
UCLASS()
class GBLAB_API AGB_WorldManager_Test : public AGB_WorldManager
{
	GENERATED_BODY()
	
protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

	void PostInitializeComponents() override;

	AActor* pin1BodyActor = nullptr;;
	AActor* pin2BodyActor = nullptr;;

public:
	AGB_WorldManager_Test();
	// Called every frame
	virtual void Tick(float DeltaTime) override;
};
