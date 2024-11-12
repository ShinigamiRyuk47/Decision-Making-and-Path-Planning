#include <iostream>
#include <list>
#include <unordered_set>
#include <string>
#include <vector>

using namespace std;

// Assuming the necessary classes and functions are defined elsewhere
// Including: Action, Condition, ConditionHasher, ConditionComparator

void updateActionWithSymbols(Action& action, const list<string>& perm_list) {
    // Update the arguments
    action.set_args(perm_list);

    // Update the preconditions
    unordered_set<Condition, ConditionHasher, ConditionComparator> updated_preconditions;
    for (const auto& precond : action.get_preconditions()) {
        Condition updated_precond = precond;
        updated_precond.set_args(perm_list);
        updated_preconditions.insert(updated_precond);
    }
    action.set_preconditions(updated_preconditions);

    // Update the effects
    unordered_set<Condition, ConditionHasher, ConditionComparator> updated_effects;
    for (const auto& effect : action.get_effects()) {
        Condition updated_effect = effect;
        updated_effect.set_args(perm_list);
        updated_effects.insert(updated_effect);
    }
    action.set_effects(updated_effects);
}

int main() {
    // Example usage
    Condition precond1("At", {"X", "Table"});
    Condition precond2("Clear", {"Y"});
    unordered_set<Condition, ConditionHasher, ConditionComparator> preconditions = {precond1, precond2};

    Condition effect1("Holding", {"X"});
    unordered_set<Condition, ConditionHasher, ConditionComparator> effects = {effect1};

    Action action("Move", {"X", "Y"}, preconditions, effects);

    list<string> perm_list = {"A", "B"};
    updateActionWithSymbols(action, perm_list);

    // Print the updated action
    cout << "Updated Action: " << action << endl;

    return 0;
}