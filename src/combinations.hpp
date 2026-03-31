// combinations.h
#ifndef COMBINATIONS_H
#define COMBINATIONS_H

#include <vector>

void generateCombinations(int start, int n, int k, std::vector<int>& temp, std::vector<std::vector<int>>& result) {
    if (static_cast<int>(temp.size()) == k) {
        result.push_back(temp);
        return;
    }
    if (start == n) return;

    // Include the current element and move to the next
    temp.push_back(start);
    generateCombinations(start + 1, n, k, temp, result);

    // Exclude the current element and move to the next
    temp.pop_back();
    generateCombinations(start + 1, n, k, temp, result);
}

// Function to generate all combinations of length k from n elements
void combinations(int n, int k, std::vector<std::vector<int>>& combos) {
    std::vector<int> temp;
    generateCombinations(0, n, k, temp, combos);
}

#endif // COMBINATIONS_H