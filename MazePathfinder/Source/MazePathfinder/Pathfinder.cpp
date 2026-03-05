// Pathfinder.cpp
// Implementation of the main pathfinder actor

#include "Pathfinder.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

APathfinder::APathfinder()
{
    PrimaryActorTick.bCanEverTick = true;

    // Initialize default values
    Grid = nullptr;
    DijkstraAlgorithm = nullptr;
    AStarAlgorithm = nullptr;
    CurrentVisualizationStep = 0;
    VisualizationTimer = 0.0f;
    bIsVisualizationPlaying = false;
}

void APathfinder::BeginPlay()
{
    Super::BeginPlay();

    // Create algorithm instances
    DijkstraAlgorithm = NewObject<UDijkstraAlgorithm>(this);
    AStarAlgorithm = NewObject<UAStarAlgorithm>(this);

    // Initialize the grid
    InitializeGrid();

    // Auto find path if enabled
    if (bAutoFindPath && StartPointActor && EndPointActor)
    {
        FPathfindingResult Result = FindPath();
        
        if (bDrawGrid)
        {
            DrawGrid();
        }

        if (Result.bPathFound)
        {
            if (bVisualizeProcess)
            {
                StartProcessVisualization();
            }
            else
            {
                DrawPath(Result);
            }
        }
    }
}

void APathfinder::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    // Update visualization if playing
    if (bIsVisualizationPlaying)
    {
        UpdateProcessVisualization(DeltaTime);
    }
}

void APathfinder::InitializeGrid()
{
    // Create the grid object
    Grid = NewObject<UMazeGrid>(this);

    // Use actor location as grid origin if not specified
    FVector Origin = GridOrigin;
    if (Origin.IsZero())
    {
        Origin = GetActorLocation();
    }

    // Initialize the grid
    Grid->InitializeGrid(GridWidth, GridHeight, CellSize, Origin);

    // Scan the world for obstacles
    UWorld* World = GetWorld();
    if (World)
    {
        Grid->ScanWorldForObstacles(World, WallTag, TraceHeight, WallHeightThreshold);
    }

    UE_LOG(LogTemp, Log, TEXT("Pathfinder: Grid initialized at %s, Size: %dx%d, CellSize: %.1f"),
           *Origin.ToString(), GridWidth, GridHeight, CellSize);
}

FPathfindingResult APathfinder::FindPath()
{
    switch (SelectedAlgorithm)
    {
        case EPathfindingAlgorithm::Dijkstra:
            return FindPathDijkstra();
        case EPathfindingAlgorithm::AStar:
        default:
            return FindPathAStar();
    }
}

FPathfindingResult APathfinder::FindPathDijkstra()
{
    FPathfindingResult Result;
    Result.bPathFound = false;

    if (!Grid || !DijkstraAlgorithm)
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: Grid or algorithm not initialized"));
        return Result;
    }

    if (!StartPointActor || !EndPointActor)
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: Start or end point actor not set"));
        return Result;
    }

    // Get start and end positions
    FVector StartPos = StartPointActor->GetActorLocation();
    FVector EndPos = EndPointActor->GetActorLocation();

    // Convert to grid coordinates
    int32 StartX, StartY, EndX, EndY;
    if (!Grid->WorldToGrid(StartPos, StartX, StartY))
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: Start position is outside grid bounds"));
        return Result;
    }
    if (!Grid->WorldToGrid(EndPos, EndX, EndY))
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: End position is outside grid bounds"));
        return Result;
    }

    UE_LOG(LogTemp, Log, TEXT("Pathfinder: Finding path with Dijkstra from (%d,%d) to (%d,%d)"),
           StartX, StartY, EndX, EndY);

    // Find path
    Result = DijkstraAlgorithm->FindPath(Grid, StartX, StartY, EndX, EndY, bVisualizeProcess);
    LastResult = Result;

    // Store visualization steps
    if (bVisualizeProcess)
    {
        VisualizationSteps = DijkstraAlgorithm->GetRecordedSteps();
    }

    return Result;
}

FPathfindingResult APathfinder::FindPathAStar()
{
    FPathfindingResult Result;
    Result.bPathFound = false;

    if (!Grid || !AStarAlgorithm)
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: Grid or algorithm not initialized"));
        return Result;
    }

    if (!StartPointActor || !EndPointActor)
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: Start or end point actor not set"));
        return Result;
    }

    // Get start and end positions
    FVector StartPos = StartPointActor->GetActorLocation();
    FVector EndPos = EndPointActor->GetActorLocation();

    // Convert to grid coordinates
    int32 StartX, StartY, EndX, EndY;
    if (!Grid->WorldToGrid(StartPos, StartX, StartY))
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: Start position is outside grid bounds"));
        return Result;
    }
    if (!Grid->WorldToGrid(EndPos, EndX, EndY))
    {
        UE_LOG(LogTemp, Error, TEXT("Pathfinder: End position is outside grid bounds"));
        return Result;
    }

    UE_LOG(LogTemp, Log, TEXT("Pathfinder: Finding path with A* from (%d,%d) to (%d,%d)"),
           StartX, StartY, EndX, EndY);

    // Find path
    Result = AStarAlgorithm->FindPath(Grid, StartX, StartY, EndX, EndY, bVisualizeProcess);
    LastResult = Result;

    // Store visualization steps
    if (bVisualizeProcess)
    {
        VisualizationSteps = AStarAlgorithm->GetRecordedSteps();
    }

    return Result;
}

void APathfinder::ClearVisualization()
{
    // Flush all debug draw
    UWorld* World = GetWorld();
    if (World)
    {
        FlushPersistentDebugLines(World);
    }

    // Reset visualization state
    bIsVisualizationPlaying = false;
    CurrentVisualizationStep = 0;
    VisualizationTimer = 0.0f;
}

void APathfinder::DrawGrid()
{
    if (!Grid)
    {
        return;
    }

    UWorld* World = GetWorld();
    if (!World)
    {
        return;
    }

    float HalfCell = CellSize * 0.5f;

    // Draw grid lines
    for (int32 X = 0; X <= GridWidth; ++X)
    {
        FVector Start = Grid->GridToWorld(X, 0) - FVector(HalfCell, HalfCell, 0) + FVector(0, 0, VisualizationHeightOffset);
        FVector End = Grid->GridToWorld(X, GridHeight - 1) - FVector(HalfCell, -HalfCell, 0) + FVector(0, 0, VisualizationHeightOffset);
        DrawDebugLine(World, Start, End, GridColor, DebugDrawDuration < 0, DebugDrawDuration, 0, 1.0f);
    }

    for (int32 Y = 0; Y <= GridHeight; ++Y)
    {
        FVector Start = Grid->GridToWorld(0, Y) - FVector(HalfCell, HalfCell, 0) + FVector(0, 0, VisualizationHeightOffset);
        FVector End = Grid->GridToWorld(GridWidth - 1, Y) + FVector(HalfCell, -HalfCell, 0) + FVector(0, 0, VisualizationHeightOffset);
        DrawDebugLine(World, Start, End, GridColor, DebugDrawDuration < 0, DebugDrawDuration, 0, 1.0f);
    }

    // Draw wall cells
    if (bDrawWalls)
    {
        const TArray<FGridNode>& Nodes = Grid->GetNodes();
        for (const FGridNode& Node : Nodes)
        {
            if (!Node.bIsWalkable)
            {
                FVector Pos = GetVisualizationPosition(Node.WorldPosition);
                DrawDebugBox(World, Pos, FVector(HalfCell * 0.8f, HalfCell * 0.8f, 10.0f), WallColor, DebugDrawDuration < 0, DebugDrawDuration, 0, 2.0f);
            }
        }
    }
}

void APathfinder::DrawPath(const FPathfindingResult& Result)
{
    if (!Result.bPathFound || Result.PathPositions.Num() < 2)
    {
        return;
    }

    UWorld* World = GetWorld();
    if (!World)
    {
        return;
    }

    // Draw path lines
    for (int32 i = 0; i < Result.PathPositions.Num() - 1; ++i)
    {
        FVector Start = GetVisualizationPosition(Result.PathPositions[i]);
        FVector End = GetVisualizationPosition(Result.PathPositions[i + 1]);
        DrawDebugLine(World, Start, End, PathColor, DebugDrawDuration < 0, DebugDrawDuration, 0, PathLineThickness);
    }

    // Draw path nodes
    for (int32 i = 0; i < Result.PathPositions.Num(); ++i)
    {
        FVector Pos = GetVisualizationPosition(Result.PathPositions[i]);
        FColor Color = PathColor;

        if (i == 0)
        {
            Color = StartColor;
        }
        else if (i == Result.PathPositions.Num() - 1)
        {
            Color = EndColor;
        }

        DrawDebugSphere(World, Pos, NodeSphereRadius, 12, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 2.0f);
    }

    UE_LOG(LogTemp, Log, TEXT("Pathfinder: Drew path with %d nodes"), Result.PathPositions.Num());
}

void APathfinder::StartProcessVisualization()
{
    if (VisualizationSteps.Num() == 0)
    {
        UE_LOG(LogTemp, Warning, TEXT("Pathfinder: No visualization steps to play"));
        return;
    }

    // Reset visualization state
    CurrentVisualizationStep = 0;
    VisualizationTimer = 0.0f;
    bIsVisualizationPlaying = true;

    UE_LOG(LogTemp, Log, TEXT("Pathfinder: Starting process visualization with %d steps"), VisualizationSteps.Num());
}

void APathfinder::StopProcessVisualization()
{
    bIsVisualizationPlaying = false;
}

void APathfinder::UpdateProcessVisualization(float DeltaTime)
{
    if (!bIsVisualizationPlaying || VisualizationSteps.Num() == 0)
    {
        return;
    }

    VisualizationTimer += DeltaTime;

    // Process steps based on timer
    while (VisualizationTimer >= StepVisualizationDelay && CurrentVisualizationStep < VisualizationSteps.Num())
    {
        DrawVisualizationStep(VisualizationSteps[CurrentVisualizationStep]);
        CurrentVisualizationStep++;
        VisualizationTimer -= StepVisualizationDelay;
    }

    // Check if visualization is complete
    if (CurrentVisualizationStep >= VisualizationSteps.Num())
    {
        bIsVisualizationPlaying = false;
        
        // Draw the final path
        if (LastResult.bPathFound)
        {
            DrawPath(LastResult);
        }

        UE_LOG(LogTemp, Log, TEXT("Pathfinder: Process visualization complete"));
    }
}

void APathfinder::DrawNode(const FGridNode& Node)
{
    UWorld* World = GetWorld();
    if (!World)
    {
        return;
    }

    FVector Pos = GetVisualizationPosition(Node.WorldPosition);
    FColor Color = GetColorForState(Node.State);

    DrawDebugSphere(World, Pos, NodeSphereRadius * 0.8f, 8, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 1.5f);
}

void APathfinder::DrawVisualizationStep(const FPathfindingStep& Step)
{
    if (!Grid)
    {
        return;
    }

    UWorld* World = GetWorld();
    if (!World)
    {
        return;
    }

    const FGridNode* Node = Grid->GetNodeByIndex(Step.NodeIndex);
    if (!Node)
    {
        return;
    }

    FVector Pos = GetVisualizationPosition(Node->WorldPosition);
    FColor Color = GetColorForState(Step.NewState);

    // Draw the node with appropriate visualization
    switch (Step.NewState)
    {
        case ENodeState::Start:
            DrawDebugSphere(World, Pos, NodeSphereRadius * 1.2f, 12, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 3.0f);
            break;

        case ENodeState::End:
            DrawDebugSphere(World, Pos, NodeSphereRadius * 1.2f, 12, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 3.0f);
            break;

        case ENodeState::InOpenSet:
            DrawDebugSphere(World, Pos, NodeSphereRadius * 0.6f, 6, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 1.0f);
            break;

        case ENodeState::InClosedSet:
            DrawDebugSphere(World, Pos, NodeSphereRadius * 0.7f, 8, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 1.5f);
            break;

        case ENodeState::Path:
            DrawDebugSphere(World, Pos, NodeSphereRadius, 12, Color, DebugDrawDuration < 0, DebugDrawDuration, 0, 2.0f);
            break;

        default:
            break;
    }
}

FColor APathfinder::GetColorForState(ENodeState State) const
{
    switch (State)
    {
        case ENodeState::Start:
            return StartColor;
        case ENodeState::End:
            return EndColor;
        case ENodeState::InOpenSet:
            return OpenSetColor;
        case ENodeState::InClosedSet:
            return ClosedSetColor;
        case ENodeState::Path:
            return PathColor;
        case ENodeState::Wall:
            return WallColor;
        default:
            return FColor::White;
    }
}

FVector APathfinder::GetVisualizationPosition(const FVector& WorldPosition) const
{
    return WorldPosition + FVector(0, 0, VisualizationHeightOffset);
}
