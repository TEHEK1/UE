// Pathfinder.h
// Main actor class that manages pathfinding and visualization

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "MazeGrid.h"
#include "PathfindingAlgorithm.h"
#include "Pathfinder.generated.h"

/**
 * APathfinder - Main actor that manages the maze grid, pathfinding, and visualization
 * Place this actor in the level and configure the grid parameters
 */
UCLASS(Blueprintable)
class MAZEPATHFINDER_API APathfinder : public AActor
{
    GENERATED_BODY()

public:
    APathfinder();

protected:
    virtual void BeginPlay() override;

public:
    virtual void Tick(float DeltaTime) override;

    // ========================================================================
    // Grid Configuration
    // ========================================================================

    /** Width of the grid in cells */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings", meta = (ClampMin = "1"))
    int32 GridWidth = 20;

    /** Height of the grid in cells */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings", meta = (ClampMin = "1"))
    int32 GridHeight = 20;

    /** Size of each cell in world units */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings", meta = (ClampMin = "10.0"))
    float CellSize = 100.0f;

    /** World position of the grid origin (bottom-left corner) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings")
    FVector GridOrigin = FVector::ZeroVector;

    /** Tag used to identify wall actors (leave empty to use height detection) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings")
    FName WallTag = FName("Wall");

    /** Height from which to trace down when scanning for obstacles */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings", meta = (ClampMin = "100.0"))
    float TraceHeight = 500.0f;

    /** Minimum height difference to consider as a wall */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Grid Settings", meta = (ClampMin = "10.0"))
    float WallHeightThreshold = 50.0f;

    // ========================================================================
    // Pathfinding Configuration
    // ========================================================================

    /** Reference to the start point actor */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pathfinding")
    AActor* StartPointActor;

    /** Reference to the end point actor */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pathfinding")
    AActor* EndPointActor;

    /** Which algorithm to use for pathfinding */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pathfinding")
    EPathfindingAlgorithm SelectedAlgorithm = EPathfindingAlgorithm::AStar;

    /** Whether to automatically find path on BeginPlay */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pathfinding")
    bool bAutoFindPath = true;

    /** Whether to visualize the pathfinding process step by step */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Pathfinding")
    bool bVisualizeProcess = true;

    // ========================================================================
    // Visualization Settings
    // ========================================================================

    /** Duration for debug draw (0 = one frame, -1 = persistent) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization")
    float DebugDrawDuration = -1.0f;

    /** Thickness of path lines */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization", meta = (ClampMin = "1.0"))
    float PathLineThickness = 5.0f;

    /** Size of node spheres */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization", meta = (ClampMin = "5.0"))
    float NodeSphereRadius = 15.0f;

    /** Height offset for visualization (above ground) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization")
    float VisualizationHeightOffset = 50.0f;

    /** Color for the final path */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor PathColor = FColor::Green;

    /** Color for start node */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor StartColor = FColor::Blue;

    /** Color for end node */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor EndColor = FColor::Red;

    /** Color for nodes in open set (candidates) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor OpenSetColor = FColor::Yellow;

    /** Color for nodes in closed set (visited) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor ClosedSetColor = FColor::Orange;

    /** Color for wall/blocked cells */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor WallColor = FColor(50, 50, 50);

    /** Color for grid lines */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Colors")
    FColor GridColor = FColor(100, 100, 100, 128);

    /** Whether to draw the grid */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Options")
    bool bDrawGrid = true;

    /** Whether to draw wall cells */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Options")
    bool bDrawWalls = true;

    /** Time between visualization steps (seconds) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Visualization|Process", meta = (ClampMin = "0.01"))
    float StepVisualizationDelay = 0.05f;

    // ========================================================================
    // Public Functions
    // ========================================================================

    /** Initialize the grid and scan for obstacles */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    void InitializeGrid();

    /** Find path using the selected algorithm */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    FPathfindingResult FindPath();

    /** Find path using Dijkstra's algorithm */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    FPathfindingResult FindPathDijkstra();

    /** Find path using A* algorithm */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    FPathfindingResult FindPathAStar();

    /** Clear all visualizations */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    void ClearVisualization();

    /** Draw the grid */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    void DrawGrid();

    /** Draw the final path */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    void DrawPath(const FPathfindingResult& Result);

    /** Start step-by-step visualization of the pathfinding process */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    void StartProcessVisualization();

    /** Stop the step-by-step visualization */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    void StopProcessVisualization();

    /** Get the maze grid */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    UMazeGrid* GetGrid() const { return Grid; }

    /** Get the last pathfinding result */
    UFUNCTION(BlueprintCallable, Category = "Pathfinder")
    const FPathfindingResult& GetLastResult() const { return LastResult; }

protected:
    // ========================================================================
    // Internal State
    // ========================================================================

    /** The maze grid */
    UPROPERTY()
    UMazeGrid* Grid;

    /** Dijkstra algorithm instance */
    UPROPERTY()
    UDijkstraAlgorithm* DijkstraAlgorithm;

    /** A* algorithm instance */
    UPROPERTY()
    UAStarAlgorithm* AStarAlgorithm;

    /** Last pathfinding result */
    FPathfindingResult LastResult;

    /** Recorded steps for visualization */
    TArray<FPathfindingStep> VisualizationSteps;

    /** Current step index in visualization */
    int32 CurrentVisualizationStep;

    /** Timer for step visualization */
    float VisualizationTimer;

    /** Is visualization currently playing? */
    bool bIsVisualizationPlaying;

    // ========================================================================
    // Internal Functions
    // ========================================================================

    /** Update step-by-step visualization */
    void UpdateProcessVisualization(float DeltaTime);

    /** Draw a single node based on its state */
    void DrawNode(const FGridNode& Node);

    /** Draw a step in the visualization */
    void DrawVisualizationStep(const FPathfindingStep& Step);

    /** Get color for a node state */
    FColor GetColorForState(ENodeState State) const;

    /** Get world position with height offset for visualization */
    FVector GetVisualizationPosition(const FVector& WorldPosition) const;
};
