from abc import ABC, abstractmethod


class NavigationAdapter(ABC):
    operator_required = False

    @abstractmethod
    async def navigate_to(self, station_id: str) -> None:
        """Return on arrival. Raise on failure or cancellation."""

    @abstractmethod
    def get_status(self) -> dict:
        """Report the current navigation status and target."""

    @abstractmethod
    async def cancel(self) -> None:
        """Stop any owned movement and await its cancellation."""

    def confirm_arrival(self, station_id: str) -> bool:
        return False
