// PathfindingAlgorithm.h
// Base class and implementations for pathfinding algorithms

#pragma once

#include "CoreMinimal.h"
#include "MazeGrid.h"
#include "PathfindingAlgorithm.generated.h"

/**
 * Enum for selecting pathfinding algorithm
 */
UENUM(BlueprintType)
enum class EPathfindingAlgorithm : uint8
{
    Dijkstra    UMETA(DisplayName = "Dijkstra"),
    AStar       UMETA(DisplayName = "A*")
};

/**
 * Struct to hold pathfinding result
 */
USTRUCT(BlueprintType)
struct FPathfindingResult
{
    GENERATED_BODY()

    // Was a path found?
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    bool bPathFound;

    // The path as a list of node indices
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    TArray<int32> PathIndices;

    // The path as world positions
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    TArray<FVector> PathPositions;

    // Total path cost
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float TotalCost;

    // Number of nodes visited during search
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    int32 NodesVisited;

    // Number of nodes added to open set
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    int32 NodesExplored;

    // Time taken to find path (in milliseconds)
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float ExecutionTimeMs;

    FPathfindingResult()
        : bPathFound(false)
        , TotalCost(0.0f)
        , NodesVisited(0)
        , NodesExplored(0)
        , ExecutionTimeMs(0.0f)
    {
    }
};

/**
 * Struct to record a single step in the pathfinding process (for visualization)
 */
USTRUCT(BlueprintType)
struct FPathfindingStep
{
    GENERATED_BODY()

    // Index of the node being processed
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    int32 NodeIndex;

    // New state of the node
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    ENodeState NewState;

    // Current G cost of the node
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float GCost;

    // Current F cost of the node (G + H for A*, just G for Dijkstra)
    UPROPERTY(BlueprintReadOnly, Category = "Pathfinding")
    float FCost;

    FPathfindingStep()
        : NodeIndex(-1)
        , NewState(ENodeState::Unvisited)
        , GCost(0.0f)
        , FCost(0.0f)
    {
    }

    FPathfindingStep(int32 InIndex, ENodeState InState, float InGCost, float InFCost)
        : NodeIndex(InIndex)
        , NewState(InState)
        , GCost(InGCost)
        , FCost(InFCost)
    {
    }
};

/**
 * UPathfindingAlgorithm - Base class for pathfinding algorithms
 * Provides common functionality and interface for Dijkstra and A*
 */
UCLASS(Abstract, BlueprintType)
class MAZEPATHFINDER_API UPathfindingAlgorithm : public UObject
{
    GENERATED_BODY()

public:
    UPathfindingAlgorithm();

    /**
     * Find a path from start to end on the given grid
     * @param Grid - The maze grid to search
     * @param StartX - Start X coordinate
     * @param StartY - Start Y coordinate
     * @param EndX - End X coordinate
     * @param EndY - End Y coordinate
     * @param bRecordSteps - Whether to record steps for visualization
     * @return Pathfinding result
     */
    UFUNCTION(BlueprintCallable, Category = "Pathfinding")
    virtual FPathfindingResult FindPath(UMazeGrid* Grid, int32 StartX, int32 StartY, int32 EndX, int32 EndY, bool bRecordSteps = false);

    /**
     * Get the recorded steps from the last pathfinding operation
     * @return Array of pathfinding steps
     */
    UFUNCTION(BlueprintCallable, Category = "Pathfinding")
    const TArray<FPathfindingStep>& GetRecordedSteps() const { return RecordedSteps; }

    /**
     * Get the name of this algorithm
     * @return Algorithm name
     */
    UFUNCTION(BlueprintCallable, Category = "Pathfinding")
    virtual FString GetAlgorithmName() const { return TEXT("Base"); }

protected:
    /**
     * Calculate the heuristic cost from a node to the goal
     * Override in derived classes for different heuristics
     * @param Grid - The maze grid
     * @param FromX - Current X coordinate
     * @param FromY - Current Y coordinate
     * @param ToX - Goal X coordinate
     * @param ToY - Goal Y coordinate
     * @return Heuristic cost estimate
     */
    virtual float CalculateHeuristic(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const;

    /**
     * Calculate the cost to move from one node to an adjacent node
     * @param Grid - The maze grid
     * @param FromX - Current X coordinate
     * @param FromY - Current Y coordinate
     * @param ToX - Neighbor X coordinate
     * @param ToY - Neighbor Y coordinate
     * @return Movement cost
     */
    virtual float CalculateMovementCost(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const;

    /**
     * Reconstruct the path from end to start using parent pointers
     * @param Grid - The maze grid
     * @param EndIndex - Index of the end node
     * @return Array of node indices forming the path (start to end)
     */
    TArray<int32> ReconstructPath(UMazeGrid* Grid, int32 EndIndex) const;

    /**
     * Record a step in the pathfinding process
     * @param NodeIndex - Index of the node
     * @param State - New state of the node
     * @param GCost - Current G cost
     * @param FCost - Current F cost
     */
    void RecordStep(int32 NodeIndex, ENodeState State, float GCost, float FCost);

    // Whether to record steps for visualization
    bool bShouldRecordSteps;

    // Recorded steps from the last pathfinding operation
    UPROPERTY()
    TArray<FPathfindingStep> RecordedSteps;
};

/**
 * UDijkstraAlgorithm - Implementation of Dijkstra's algorithm
 * Finds the shortest path without using heuristics
 */
UCLASS(BlueprintType)
class MAZEPATHFINDER_API UDijkstraAlgorithm : public UPathfindingAlgorithm
{
    GENERATED_BODY()

public:
    virtual FPathfindingResult FindPath(UMazeGrid* Grid, int32 StartX, int32 StartY, int32 EndX, int32 EndY, bool bRecordSteps = false) override;
    virtual FString GetAlgorithmName() const override { return TEXT("Dijkstra"); }

protected:
    // Dijkstra uses no heuristic (returns 0)
    virtual float CalculateHeuristic(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const override;
};

/**
 * UAStarAlgorithm - Implementation of A* algorithm
 * Uses heuristics to guide the search towards the goal
 */
UCLASS(BlueprintType)
class MAZEPATHFINDER_API UAStarAlgorithm : public UPathfindingAlgorithm
{
    GENERATED_BODY()

public:
    virtual FPathfindingResult FindPath(UMazeGrid* Grid, int32 StartX, int32 StartY, int32 EndX, int32 EndY, bool bRecordSteps = false) override;
    virtual FString GetAlgorithmName() const override { return TEXT("A*"); }

protected:
    // A* uses Manhattan distance as heuristic
    virtual float CalculateHeuristic(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const override;
};
