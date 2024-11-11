#include <vector>
#include <string>
#include <algorithm>
#include <iostream>

using namespace std;

// Function to generate all combinations of symbols
void generateCombinations(const vector<string>& symbols, int r, vector<vector<string>>& combinations, vector<string>& combination, int start) {
    if (combination.size() == r) {
        combinations.push_back(combination);
        return;
    }

    for (int i = start; i < symbols.size(); ++i) {
        combination.push_back(symbols[i]);
        generateCombinations(symbols, r, combinations, combination, i + 1);
        combination.pop_back();
    }
}

// Function to generate all permutations of a combination
void generatePermutations(const vector<string>& combination, vector<vector<string>>& permutations) {
    vector<string> perm = combination;
    sort(perm.begin(), perm.end());
    do {
        permutations.push_back(perm);
    } while (next_permutation(perm.begin(), perm.end()));
}

// Function to generate all permutations and combinations of symbols based on the number of action arguments
vector<vector<string>> generatePNC(const vector<string>& symbols, int numArgs) {
    vector<vector<string>> combinations;
    vector<string> combination;
    generateCombinations(symbols, numArgs, combinations, combination, 0);

    vector<vector<string>> permutations;
    for (const auto& comb : combinations) {
        generatePermutations(comb, permutations);
    }

    return permutations;
}

int main() {
    // Example usage
    vector<string> symbols = {"A", "B", "C", "D"};
    int numArgs = 3;

    vector<vector<string>> pnc = generatePNC(symbols, numArgs);

    // Print the permutations and combinations
    for (const auto& perm : pnc) {
        for (const auto& symbol : perm) {
            cout << symbol << " ";
        }
        cout << endl;
    }

    return 0;
}