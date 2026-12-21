import unittest

from trace_readiness import TraceReview


class TraceReviewTest(unittest.TestCase):
    def sample(self):
        return dict(sequence=1, review_time=10, state_time=9.9, frame="NED",
                    link_ok=True, intervention=False,
                    vehicles=[dict(id="sim0", position=[0, 0, 0], acknowledged=True)])

    def test_faults_latch_rejection(self):
        for change in (dict(state_time=1), dict(frame="unknown"), dict(link_ok=False),
                       dict(intervention=True), dict(vehicles=[]),
                       dict(vehicles=[dict(id="sim0", position=[0, 0, float("nan")], acknowledged=True)]),
                       dict(vehicles=[dict(id="sim0", position=[0, 0, 0], acknowledged=False)])):
            review = TraceReview(vehicle_ids=["sim0"], frame="NED", max_age_seconds=0.5)
            self.assertEqual(review.review(dict(self.sample(), **change))["disposition"], "reject")
            self.assertEqual(review.review(dict(self.sample(), sequence=2))["disposition"], "reject")

    def test_valid_sample_still_requires_review_and_duplicates_fail(self):
        review = TraceReview(vehicle_ids=["sim0"], frame="NED", max_age_seconds=0.5)
        self.assertEqual(review.review(self.sample())["disposition"], "review_required")
        self.assertEqual(review.review(self.sample())["disposition"], "reject")
