// PathfindingAlgorithm.cpp
// Implementation of pathfinding algorithms (Dijkstra and A*)

#include "PathfindingAlgorithm.h"
#include "Containers/BinaryHeap.h"

// ============================================================================
// UPathfindingAlgorithm - Base class implementation
// ============================================================================

UPathfindingAlgorithm::UPathfindingAlgorithm()
    : bShouldRecordSteps(false)
{
}

FPathfindingResult UPathfindingAlgorithm::FindPath(UMazeGrid* Grid, int32 StartX, int32 StartY, int32 EndX, int32 EndY, bool bRecordSteps)
{
    // Base implementation - should be overridden
    FPathfindingResult Result;
    Result.bPathFound = false;
    return Result;
}

float UPathfindingAlgorithm::CalculateHeuristic(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const
{
    // Default: no heuristic (Dijkstra behavior)
    return 0.0f;
}

float UPathfindingAlgorithm::CalculateMovementCost(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const
{
    // Calculate movement cost based on whether it's diagonal or cardinal
    int32 DX = FMath::Abs(ToX - FromX);
    int32 DY = FMath::Abs(ToY - FromY);

    if (DX == 1 && DY == 1)
    {
        // Diagonal movement - cost is sqrt(2) * cell size
        return Grid->GetCellSize() * 1.41421356f;
    }
    else
    {
        // Cardinal movement - cost is cell size
        return Grid->GetCellSize();
    }
}

TArray<int32> UPathfindingAlgorithm::ReconstructPath(UMazeGrid* Grid, int32 EndIndex) const
{
    TArray<int32> Path;
    
    int32 CurrentIndex = EndIndex;
    while (CurrentIndex != -1)
    {
        Path.Add(CurrentIndex);
        const FGridNode* Node = Grid->GetNodeByIndex(CurrentIndex);
        if (Node)
        {
            CurrentIndex = Node->ParentIndex;
        }
        else
        {
            break;
        }
    }

    // Reverse to get path from start to end
    Algo::Reverse(Path);
    return Path;
}

void UPathfindingAlgorithm::RecordStep(int32 NodeIndex, ENodeState State, float GCost, float FCost)
{
    if (bShouldRecordSteps)
    {
        RecordedSteps.Add(FPathfindingStep(NodeIndex, State, GCost, FCost));
    }
}

// ============================================================================
// UDijkstraAlgorithm - Dijkstra's algorithm implementation
// ============================================================================

float UDijkstraAlgorithm::CalculateHeuristic(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const
{
    // Dijkstra uses no heuristic
    return 0.0f;
}

FPathfindingResult UDijkstraAlgorithm::FindPath(UMazeGrid* Grid, int32 StartX, int32 StartY, int32 EndX, int32 EndY, bool bRecordSteps)
{
    FPathfindingResult Result;
    Result.bPathFound = false;
    Result.NodesVisited = 0;
    Result.NodesExplored = 0;

    // Clear recorded steps
    RecordedSteps.Empty();
    bShouldRecordSteps = bRecordSteps;

    // Validate input
    if (!Grid)
    {
        UE_LOG(LogTemp, Error, TEXT("Dijkstra: Invalid grid"));
        return Result;
    }

    if (!Grid->IsValidCoordinate(StartX, StartY) || !Grid->IsValidCoordinate(EndX, EndY))
    {
        UE_LOG(LogTemp, Error, TEXT("Dijkstra: Invalid start or end coordinates"));
        return Result;
    }

    // Reset grid pathfinding data
    Grid->ResetPathfindingData();

    // Get start and end indices
    int32 StartIndex = Grid->GetNodeIndex(StartX, StartY);
    int32 EndIndex = Grid->GetNodeIndex(EndX, EndY);

    FGridNode* StartNode = Grid->GetNodeByIndex(StartIndex);
    FGridNode* EndNode = Grid->GetNodeByIndex(EndIndex);

    if (!StartNode || !EndNode)
    {
        UE_LOG(LogTemp, Error, TEXT("Dijkstra: Could not get start or end node"));
        return Result;
    }

    if (!StartNode->bIsWalkable || !EndNode->bIsWalkable)
    {
        UE_LOG(LogTemp, Warning, TEXT("Dijkstra: Start or end node is not walkable"));
        return Result;
    }

    // Start timing
    double StartTime = FPlatformTime::Seconds();

    // Initialize start node
    StartNode->GCost = 0.0f;
    StartNode->FCost = 0.0f;
    StartNode->State = ENodeState::Start;
    RecordStep(StartIndex, ENodeState::Start, 0.0f, 0.0f);

    // Mark end node
    EndNode->State = ENodeState::End;
    RecordStep(EndIndex, ENodeState::End, EndNode->GCost, EndNode->FCost);

    // Priority queue (min-heap based on G cost for Dijkstra)
    TArray<FNodePriorityEntry> OpenSet;
    OpenSet.HeapPush(FNodePriorityEntry(StartIndex, 0.0f, 0.0f));
    Result.NodesExplored++;

    // Set to track nodes in open set
    TSet<int32> InOpenSet;
    InOpenSet.Add(StartIndex);

    while (OpenSet.Num() > 0)
    {
        // Get node with lowest cost
        FNodePriorityEntry CurrentEntry;
        OpenSet.HeapPop(CurrentEntry);
        int32 CurrentIndex = CurrentEntry.NodeIndex;

        // Skip if already processed
        FGridNode* CurrentNode = Grid->GetNodeByIndex(CurrentIndex);
        if (!CurrentNode || CurrentNode->State == ENodeState::InClosedSet)
        {
            continue;
        }

        Result.NodesVisited++;

        // Check if we reached the goal
        if (CurrentIndex == EndIndex)
        {
            // Path found!
            Result.bPathFound = true;
            Result.PathIndices = ReconstructPath(Grid, EndIndex);
            Result.TotalCost = CurrentNode->GCost;

            // Convert path indices to world positions
            for (int32 PathIndex : Result.PathIndices)
            {
                const FGridNode* PathNode = Grid->GetNodeByIndex(PathIndex);
                if (PathNode)
                {
                    Result.PathPositions.Add(PathNode->WorldPosition);
                }
            }

            // Mark path nodes
            for (int32 PathIndex : Result.PathIndices)
            {
                FGridNode* PathNode = Grid->GetNodeByIndex(PathIndex);
                if (PathNode && PathIndex != StartIndex && PathIndex != EndIndex)
                {
                    PathNode->State = ENodeState::Path;
                    RecordStep(PathIndex, ENodeState::Path, PathNode->GCost, PathNode->FCost);
                }
            }

            break;
        }

        // Mark current node as visited (closed set)
        if (CurrentIndex != StartIndex)
        {
            CurrentNode->State = ENodeState::InClosedSet;
            RecordStep(CurrentIndex, ENodeState::InClosedSet, CurrentNode->GCost, CurrentNode->FCost);
        }
        InOpenSet.Remove(CurrentIndex);

        // Get neighbors
        TArray<int32> Neighbors = Grid->GetNeighborIndices(CurrentNode->X, CurrentNode->Y, false); // No diagonals for simpler maze

        for (int32 NeighborIndex : Neighbors)
        {
            FGridNode* NeighborNode = Grid->GetNodeByIndex(NeighborIndex);
            if (!NeighborNode || !NeighborNode->bIsWalkable)
            {
                continue;
            }

            // Skip if already in closed set
            if (NeighborNode->State == ENodeState::InClosedSet)
            {
                continue;
            }

            // Calculate tentative G cost
            float MovementCost = CalculateMovementCost(Grid, CurrentNode->X, CurrentNode->Y, NeighborNode->X, NeighborNode->Y);
            float TentativeGCost = CurrentNode->GCost + MovementCost;

            // Check if this path is better
            if (TentativeGCost < NeighborNode->GCost)
            {
                // Update neighbor
                NeighborNode->ParentIndex = CurrentIndex;
                NeighborNode->GCost = TentativeGCost;
                NeighborNode->FCost = TentativeGCost; // For Dijkstra, F = G

                // Add to open set if not already there
                if (!InOpenSet.Contains(NeighborIndex))
                {
                    OpenSet.HeapPush(FNodePriorityEntry(NeighborIndex, NeighborNode->FCost, 0.0f));
                    InOpenSet.Add(NeighborIndex);
                    Result.NodesExplored++;

                    if (NeighborIndex != EndIndex)
                    {
                        NeighborNode->State = ENodeState::InOpenSet;
                        RecordStep(NeighborIndex, ENodeState::InOpenSet, NeighborNode->GCost, NeighborNode->FCost);
                    }
                }
            }
        }
    }

    // Calculate execution time
    double EndTime = FPlatformTime::Seconds();
    Result.ExecutionTimeMs = (EndTime - StartTime) * 1000.0;

    if (!Result.bPathFound)
    {
        UE_LOG(LogTemp, Warning, TEXT("Dijkstra: No path found from (%d,%d) to (%d,%d)"), StartX, StartY, EndX, EndY);
    }
    else
    {
        UE_LOG(LogTemp, Log, TEXT("Dijkstra: Path found! Length: %d, Cost: %.2f, Visited: %d, Explored: %d, Time: %.3fms"),
               Result.PathIndices.Num(), Result.TotalCost, Result.NodesVisited, Result.NodesExplored, Result.ExecutionTimeMs);
    }

    return Result;
}

// ============================================================================
// UAStarAlgorithm - A* algorithm implementation
// ============================================================================

float UAStarAlgorithm::CalculateHeuristic(UMazeGrid* Grid, int32 FromX, int32 FromY, int32 ToX, int32 ToY) const
{
    // Use Manhattan distance as heuristic (admissible for 4-connectivity grid)
    return Grid->GetManhattanDistance(FromX, FromY, ToX, ToY);
}

FPathfindingResult UAStarAlgorithm::FindPath(UMazeGrid* Grid, int32 StartX, int32 StartY, int32 EndX, int32 EndY, bool bRecordSteps)
{
    FPathfindingResult Result;
    Result.bPathFound = false;
    Result.NodesVisited = 0;
    Result.NodesExplored = 0;

    // Clear recorded steps
    RecordedSteps.Empty();
    bShouldRecordSteps = bRecordSteps;

    // Validate input
    if (!Grid)
    {
        UE_LOG(LogTemp, Error, TEXT("A*: Invalid grid"));
        return Result;
    }

    if (!Grid->IsValidCoordinate(StartX, StartY) || !Grid->IsValidCoordinate(EndX, EndY))
    {
        UE_LOG(LogTemp, Error, TEXT("A*: Invalid start or end coordinates"));
        return Result;
    }

    // Reset grid pathfinding data
    Grid->ResetPathfindingData();

    // Get start and end indices
    int32 StartIndex = Grid->GetNodeIndex(StartX, StartY);
    int32 EndIndex = Grid->GetNodeIndex(EndX, EndY);

    FGridNode* StartNode = Grid->GetNodeByIndex(StartIndex);
    FGridNode* EndNode = Grid->GetNodeByIndex(EndIndex);

    if (!StartNode || !EndNode)
    {
        UE_LOG(LogTemp, Error, TEXT("A*: Could not get start or end node"));
        return Result;
    }

    if (!StartNode->bIsWalkable || !EndNode->bIsWalkable)
    {
        UE_LOG(LogTemp, Warning, TEXT("A*: Start or end node is not walkable"));
        return Result;
    }

    // Start timing
    double StartTime = FPlatformTime::Seconds();

    // Initialize start node
    StartNode->GCost = 0.0f;
    StartNode->HCost = CalculateHeuristic(Grid, StartX, StartY, EndX, EndY);
    StartNode->CalculateFCost();
    StartNode->State = ENodeState::Start;
    RecordStep(StartIndex, ENodeState::Start, 0.0f, StartNode->FCost);

    // Mark end node
    EndNode->State = ENodeState::End;
    RecordStep(EndIndex, ENodeState::End, EndNode->GCost, EndNode->FCost);

    // Priority queue (min-heap based on F cost)
    TArray<FNodePriorityEntry> OpenSet;
    OpenSet.HeapPush(FNodePriorityEntry(StartIndex, StartNode->FCost, StartNode->HCost));
    Result.NodesExplored++;

    // Set to track nodes in open set
    TSet<int32> InOpenSet;
    InOpenSet.Add(StartIndex);

    while (OpenSet.Num() > 0)
    {
        // Get node with lowest F cost
        FNodePriorityEntry CurrentEntry;
        OpenSet.HeapPop(CurrentEntry);
        int32 CurrentIndex = CurrentEntry.NodeIndex;

        // Skip if already processed
        FGridNode* CurrentNode = Grid->GetNodeByIndex(CurrentIndex);
        if (!CurrentNode || CurrentNode->State == ENodeState::InClosedSet)
        {
            continue;
        }

        Result.NodesVisited++;

        // Check if we reached the goal
        if (CurrentIndex == EndIndex)
        {
            // Path found!
            Result.bPathFound = true;
            Result.PathIndices = ReconstructPath(Grid, EndIndex);
            Result.TotalCost = CurrentNode->GCost;

            // Convert path indices to world positions
            for (int32 PathIndex : Result.PathIndices)
            {
                const FGridNode* PathNode = Grid->GetNodeByIndex(PathIndex);
                if (PathNode)
                {
                    Result.PathPositions.Add(PathNode->WorldPosition);
                }
            }

            // Mark path nodes
            for (int32 PathIndex : Result.PathIndices)
            {
                FGridNode* PathNode = Grid->GetNodeByIndex(PathIndex);
                if (PathNode && PathIndex != StartIndex && PathIndex != EndIndex)
                {
                    PathNode->State = ENodeState::Path;
                    RecordStep(PathIndex, ENodeState::Path, PathNode->GCost, PathNode->FCost);
                }
            }

            break;
        }

        // Mark current node as visited (closed set)
        if (CurrentIndex != StartIndex)
        {
            CurrentNode->State = ENodeState::InClosedSet;
            RecordStep(CurrentIndex, ENodeState::InClosedSet, CurrentNode->GCost, CurrentNode->FCost);
        }
        InOpenSet.Remove(CurrentIndex);

        // Get neighbors
        TArray<int32> Neighbors = Grid->GetNeighborIndices(CurrentNode->X, CurrentNode->Y, false); // No diagonals for simpler maze

        for (int32 NeighborIndex : Neighbors)
        {
            FGridNode* NeighborNode = Grid->GetNodeByIndex(NeighborIndex);
            if (!NeighborNode || !NeighborNode->bIsWalkable)
            {
                continue;
            }

            // Skip if already in closed set
            if (NeighborNode->State == ENodeState::InClosedSet)
            {
                continue;
            }

            // Calculate tentative G cost
            float MovementCost = CalculateMovementCost(Grid, CurrentNode->X, CurrentNode->Y, NeighborNode->X, NeighborNode->Y);
            float TentativeGCost = CurrentNode->GCost + MovementCost;

            // Check if this path is better
            if (TentativeGCost < NeighborNode->GCost)
            {
                // Update neighbor
                NeighborNode->ParentIndex = CurrentIndex;
                NeighborNode->GCost = TentativeGCost;
                NeighborNode->HCost = CalculateHeuristic(Grid, NeighborNode->X, NeighborNode->Y, EndX, EndY);
                NeighborNode->CalculateFCost();

                // Add to open set if not already there
                if (!InOpenSet.Contains(NeighborIndex))
                {
                    OpenSet.HeapPush(FNodePriorityEntry(NeighborIndex, NeighborNode->FCost, NeighborNode->HCost));
                    InOpenSet.Add(NeighborIndex);
                    Result.NodesExplored++;

                    if (NeighborIndex != EndIndex)
                    {
                        NeighborNode->State = ENodeState::InOpenSet;
                        RecordStep(NeighborIndex, ENodeState::InOpenSet, NeighborNode->GCost, NeighborNode->FCost);
                    }
                }
            }
        }
    }

    // Calculate execution time
    double EndTime = FPlatformTime::Seconds();
    Result.ExecutionTimeMs = (EndTime - StartTime) * 1000.0;

    if (!Result.bPathFound)
    {
        UE_LOG(LogTemp, Warning, TEXT("A*: No path found from (%d,%d) to (%d,%d)"), StartX, StartY, EndX, EndY);
    }
    else
    {
        UE_LOG(LogTemp, Log, TEXT("A*: Path found! Length: %d, Cost: %.2f, Visited: %d, Explored: %d, Time: %.3fms"),
               Result.PathIndices.Num(), Result.TotalCost, Result.NodesVisited, Result.NodesExplored, Result.ExecutionTimeMs);
    }

    return Result;
}
