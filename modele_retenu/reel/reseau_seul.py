"""Memes poids, inference neuronale sans appel au professeur/correcteur."""
from politique import Policy
class ReseauSeul(Policy):
    last_guard=False
    def reset_estimator(self):
        self.last_guard=False
