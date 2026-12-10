// Fill out your copyright notice in the Description page of Project Settings.


#include "GB_WorldManager_Bowling_CPP.h"
#include "GB_WorldSubsystem.h"

AGB_WorldManager_Bowling_CPP::AGB_WorldManager_Bowling_CPP()
{
	SceneRoot = CreateDefaultSubobject<USceneComponent>(TEXT("SceneRoot"));
	RootComponent = SceneRoot;

	mainCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	mainCamera->SetupAttachment(RootComponent);

	AutoPossessPlayer = EAutoReceiveInput::Player0;

}

void AGB_WorldManager_Bowling_CPP::PostInitializeComponents()
{
	Super::PostInitializeComponents();

	UGB_WorldSubsystem* subsystem = worldSubsystem.Get();
	if (subsystem)
	{
		pBallBodyActor = subsystem->gravityBallAddBody();
		AActor* ballActor = subsystem->gravityBallAttachSphereCollider(pBallBodyActor, FVector(), UE::Math::TRotator<double>::ZeroRotator, 1.0f);

	}
}

void AGB_WorldManager_Bowling_CPP::BeginPlay()
{
	Super::BeginPlay();

	UGB_BodyComponent* bodyComponent = gravityBallGetValidActorBodyComponent(pBallBodyActor);
	if (bodyComponent)
	{
		UE_LOG(LogTemp, Warning, TEXT("Seting Body Position"));
		gravityBallSetBodyPosition(bodyComponent, FVector(0, 0, 20));
		pBallBody = bodyComponent->pBody;
		pBallBody->dynamicFriction = 0.005f;
	}

	TArray<UGB_BodyComponent*> pinBodyComponents = gravityBallGetBodiesFromTag("Pin");
	for (auto bodyComps : pinBodyComponents)
	{
		pinBodies.push_back(bodyComps->pBody);
		pinInitPositions.push_back(bodyComps->pBody->transform.position);
		pinsReset.push_back(true);
		pinBodyIndexes[bodyComps->pBody] = pinBodies.size() - 1;
	}

	GBSimulation* pSim = &worldSubsystem->simulation;

	TArray<UGB_BodyComponent*> floorBodies = gravityBallGetBodiesFromTag("floor");
	if (floorBodies.Num() > 0)
	{
		floorBody = floorBodies[0]->pBody;
		auto enter = pSim->makeListener(
			[this](const GBManifold& manifold, GBBody* pOther)
			{
				OnFloorEnter(manifold, pOther);
			}
		);
		pSim->addEnterListener(floorBody,enter);
	}

	APlayerController* PC = GetWorld()->GetFirstPlayerController();

	if (PC)
	{
		PC->bShowMouseCursor = false;

		FInputModeGameOnly InputMode;
		PC->SetInputMode(InputMode);
	}
}

void AGB_WorldManager_Bowling_CPP::OnFloorEnter(const GBManifold& manifold, GBBody* pOther)
{
	if (pinBodyIndexes.find(pOther) != pinBodyIndexes.end())
	{
		int index = pinBodyIndexes[pOther];
		if (pinsReset[index])
		{
			pOther->transform.rotation = GBQuaternion();
			pOther->reset();
			pinsReset[index] = false;
		}
	}
}

void AGB_WorldManager_Bowling_CPP::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	APlayerController* PC = GetWorld()->GetFirstPlayerController();

	if (PC)
	{
		// Mouse look
		float MouseX, MouseY;
		PC->GetInputMouseDelta(MouseX, MouseY);

		FRotator Rotation = GetActorRotation();

		Rotation.Yaw += MouseX * 1.0f;
		Rotation.Pitch += MouseY * 1.0f;

		// Clamp pitch
		Rotation.Pitch = FMath::Clamp(Rotation.Pitch, -85.0f, 85.0f);

		SetActorRotation(Rotation);

		// Movement
		FVector forward = GetActorForwardVector();
		FVector right = GetActorRightVector();

		static float speed = 3.0f;

		if (PC->IsInputKeyDown(EKeys::W))
			SetActorLocation(GetActorLocation() + forward * DeltaTime * 100.0f * speed);

		if (PC->IsInputKeyDown(EKeys::A))
			SetActorLocation(GetActorLocation() - right * DeltaTime * 100.0f * speed);

		if (PC->IsInputKeyDown(EKeys::S))
			SetActorLocation(GetActorLocation() - forward * DeltaTime * 100.0f * speed);

		if (PC->IsInputKeyDown(EKeys::D))
			SetActorLocation(GetActorLocation() + right * DeltaTime * 100.0f * speed);

		GBVector3 gbPos = worldSubsystem->gravityBallToGBVector(GetActorLocation());

		if (PC->IsInputKeyDown(EKeys::SpaceBar))
		{
			if (pBallBody)
			{
				GBVector3 gbFwd = worldSubsystem->gravityBallToGBVector(forward).normalized();
				pBallBody->wake();
				pBallBody->transform.position = gbPos + gbFwd;
				pBallBody->velocity = gbFwd * 10.0f;
			}
		}

		if (PC->IsInputKeyDown(EKeys::Enter))
		{
			for (int i = 0; i < pinBodies.size(); i++)
			{
				pinBodies[i]->reset();
				pinBodies[i]->transform.position = pinInitPositions[i];
				pinBodies[i]->transform.rotation = GBQuaternion();
				pinsReset[i] = true;

			}
		}
	}
}
